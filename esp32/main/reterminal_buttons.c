/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "reterminal_buttons.h"

#include "reterminal_buttons_logic.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "noise_control.h"

#include <inttypes.h>
#include <string.h>
#include <time.h>

// Seeed reTerminal E series: GPIO3 green, GPIO4 right white,
// GPIO5 left white, all active-low with an internal pull-up.
// (wiki.seeedstudio.com/reterminal_e10xx_with_esphome_advanced)
#define BTN_LEFT_GPIO GPIO_NUM_5   // left white  -> prev
#define BTN_RIGHT_GPIO GPIO_NUM_4  // right white -> next

#define POLL_MS 20
#define PRESS_QUEUE_LEN 16
// Wall clock is only trusted once it is past 2025-01-01; before that
// the device has no NTP/RTC time and pressed_at_utc is null.
#define MIN_VALID_EPOCH 1735689600LL

// The daemon file the watcher polls. POST /fs/write takes a path
// relative to the user's home on the VM (AGENTS.md).
#define SIGNAL_PATH "workspace/e1001-buttons/button-press.json"

static const char *TAG = "link.buttons";

typedef struct {
    const char *direction;  // "prev" or "next"
    uint32_t seq;
    int64_t uptime_ms;
    time_t epoch;
} press_event_t;

static SemaphoreHandle_t s_lock;
static QueueHandle_t s_press_q;
static reterminal_button_state_t s_left_state;
static reterminal_button_state_t s_right_state;
static uint32_t s_left_count;
static uint32_t s_right_count;
static uint32_t s_seq;  // monotonic per boot, restarts at 1 on reboot
static const char *s_last_direction;  // "prev", "next", or NULL
static int64_t s_last_press_uptime_ms;

static void format_utc(time_t epoch, char *buf, size_t len) {
    struct tm tm;
    if (epoch < MIN_VALID_EPOCH || !gmtime_r(&epoch, &tm)) {
        buf[0] = '\0';
        return;
    }
    strftime(buf, len, "%Y-%m-%dT%H:%M:%SZ", &tm);
}

// ---- Daemon reply tracking -------------------------------------------
//
// How a daemon reply actually arrives (main/noise_control.h and
// req_on_frame() in main/noise_control.cpp): the first callback is the
// response head, with the real HTTP status and end=false when a body
// follows; each later body chunk arrives with status 0 and end=true on
// the last one. -1 means the stream is gone (reset / session ended);
// -2 (NOISE_CTRL_REQ_TOO_LARGE) that a frame too big for this board
// ended the session. So status 0 on the final frame is the *normal*
// shape of a successful reply, not a failure: the SDK's own harness
// test asserts exactly that (tests/link_daemon_requests_harness.cpp:
// a 200 head with end=false, then a chunk with status 0 and end=true).
// v1 judged the reply by the final frame's status alone, so it logged
// "write failed, status 0" for every reply, success or refusal alike,
// and threw away both the head status and the refusal body that would
// have said why. Both in-tree callers do the opposite
// (main/image_fetch.c vm_on_frame, components/muse_apps/muse_apps_vm.c
// on_frame): `if (status) status is kept`, i.e. a 0 never overwrites
// the head's status.
//
// One slot per concurrent request (REQ_MAX_STREAMS is 3). The slot is
// claimed by the sender task and released by the callback on the
// terminal frame; the ctx packs the slot index and a generation, so a
// late frame for a slot already reused by a newer request is ignored
// instead of corrupting it. No heap is used: the callback runs on the
// session task and must stay quick and non-blocking.
#define REPLY_SLOTS 3
#define REPLY_BODY_LEN 128
// How long noise_ctrl_req_send() may wait for room in the send queue:
// the same 5 s muse_apps_vm.c uses for POST /fs/write.
#define SEND_WAIT_MS 5000

typedef struct {
    bool in_use;
    uint32_t gen;
    uint32_t seq;
    int head_status;  // HTTP status from the response head; 0 until it arrives
    char body[REPLY_BODY_LEN];  // first bytes of the reply body (a refusal's text)
    size_t body_len;
} reply_state_t;

static reply_state_t s_replies[REPLY_SLOTS];
static uint32_t s_reply_gen;

// Claim a slot for one press's daemon request. Returns a token packing
// the slot index (low 8 bits) and a generation, or -1 when all three
// request streams are busy. Only the sender task claims slots; only the
// callback releases them.
static intptr_t reply_claim(uint32_t seq) {
    for (int i = 0; i < REPLY_SLOTS; i++) {
        if (!s_replies[i].in_use) {
            s_replies[i].in_use = true;
            s_replies[i].gen = ++s_reply_gen;
            s_replies[i].seq = seq;
            s_replies[i].head_status = 0;
            s_replies[i].body_len = 0;
            s_replies[i].body[0] = '\0';
            return (intptr_t)(i | ((intptr_t)s_replies[i].gen << 8));
        }
    }
    return -1;
}

// Release a slot claimed by reply_claim(). Safe to call when the
// callback already released it (a reused slot has a new generation),
// e.g. after noise_ctrl_req_cancel(), which clears the stream without
// invoking the callback.
static void reply_release(intptr_t token) {
    int slot = (int)(token & 0xFF);
    uint32_t gen = (uint32_t)(token >> 8);
    if (slot < 0 || slot >= REPLY_SLOTS) return;
    if (s_replies[slot].in_use && s_replies[slot].gen == gen) {
        s_replies[slot].in_use = false;
    }
}

// Runs on the session task: record the head status and any body bytes,
// judge only on the terminal frame. Never blocks.
static void on_daemon_frame(void *ctx, int status, const uint8_t *data,
                            size_t len, bool end) {
    intptr_t token = (intptr_t)ctx;
    int slot = (int)(token & 0xFF);
    uint32_t gen = (uint32_t)(token >> 8);
    if (slot < 0 || slot >= REPLY_SLOTS) return;
    reply_state_t *st = &s_replies[slot];
    if (!st->in_use || st->gen != gen) return;  // stale frame for a reused slot
    if (status) st->head_status = status;  // 0 = later body chunk: keep the head
    if (data && len) {
        // Keep the first bytes of the reply body: on a refusal this is
        // the daemon's reason (e.g. {"error":...}); on success it is
        // just {"ok":true} and is not logged.
        size_t n = sizeof(st->body) - 1 - st->body_len;
        if (len < n) n = len;
        memcpy(st->body + st->body_len, data, n);
        st->body_len += n;
        st->body[st->body_len] = '\0';
    }
    if (!end && status >= 0) return;  // more frames to come
    // Terminal frame: copy out, then release, so a claim racing the log
    // cannot overwrite the body being printed.
    uint32_t seq = st->seq;
    int head = st->head_status;
    char body[REPLY_BODY_LEN];
    size_t body_len = st->body_len;
    memcpy(body, st->body, body_len + 1);
    // Release only if this slot still belongs to this request: the
    // sender task may have re-claimed it (new generation) between the
    // check above and here, and clearing it would drop the new claim.
    if (st->gen == gen) st->in_use = false;
    if (status < 0) {
        ESP_LOGW(TAG, "press seq %lu: link dropped (status %d), file not written (counts kept)",
                 (unsigned long)seq, status);
    } else if (head == 200) {
        ESP_LOGI(TAG, "press seq %lu written to %s", (unsigned long)seq, SIGNAL_PATH);
    } else {
        // head 0 here means no response head ever arrived (should not
        // happen on a live session); any other value is the daemon's
        // refusal, with the start of its body.
        ESP_LOGW(TAG, "press seq %lu write refused: HTTP %d%s%s (counts kept)",
                 (unsigned long)seq, head, body_len ? ": " : "", body);
    }
}

// One daemon request at a time: at most 3 run at once on the session,
// and a burst of presses must not starve Link's own requests.
static void sender_task(void *arg) {
    (void)arg;
    press_event_t ev;
    for (;;) {
        if (xQueueReceive(s_press_q, &ev, portMAX_DELAY) != pdTRUE) continue;
        if (!noise_ctrl_is_running()) {
            ESP_LOGW(TAG, "press seq %lu dropped: Link session down (counts kept)",
                     (unsigned long)ev.seq);
            continue;
        }
        char utc[32];
        format_utc(ev.epoch, utc, sizeof(utc));
        char signal[256];
        if (utc[0]) {
            snprintf(signal, sizeof(signal),
                     "{\"direction\":\"%s\",\"seq\":%lu,"
                     "\"pressed_at_utc\":\"%s\",\"pressed_at_uptime_ms\":%lld}\n",
                     ev.direction, (unsigned long)ev.seq, utc,
                     (long long)ev.uptime_ms);
        } else {
            snprintf(signal, sizeof(signal),
                     "{\"direction\":\"%s\",\"seq\":%lu,"
                     "\"pressed_at_utc\":null,\"pressed_at_uptime_ms\":%lld}\n",
                     ev.direction, (unsigned long)ev.seq,
                     (long long)ev.uptime_ms);
        }
        // Build the /fs/write body with cJSON so the file text is a
        // properly escaped JSON string: {"path":..., "text": "{...}\n",
        // "overwrite":true, "append":false, "create_parent":true}.
        // The file itself then holds exactly the signal object above.
        cJSON *body_json = cJSON_CreateObject();
        if (!body_json) {
            ESP_LOGW(TAG, "press seq %lu: out of memory (counts kept)",
                     (unsigned long)ev.seq);
            continue;
        }
        cJSON_AddStringToObject(body_json, "path", SIGNAL_PATH);
        cJSON_AddStringToObject(body_json, "text", signal);
        cJSON_AddBoolToObject(body_json, "overwrite", true);
        cJSON_AddBoolToObject(body_json, "append", false);
        cJSON_AddBoolToObject(body_json, "create_parent", true);
        char *body = cJSON_PrintUnformatted(body_json);
        cJSON_Delete(body_json);
        if (!body) {
            ESP_LOGW(TAG, "press seq %lu: out of memory (counts kept)",
                     (unsigned long)ev.seq);
            continue;
        }
        // The gadget headers every other request on Link's session
        // carries (components/muse_apps/muse_apps_vm.c gadget_headers(),
        // components/muse/muse_chat_link.c request()): x-request-id,
        // x-app-id "hatch-web", Accept and Content-Type. v1 sent only
        // a bare content-type; POST /fs/write from muse_apps always
        // carries the full set, and the repo's
        // test_every_request_carries_the_gadgets_headers enforces it
        // for every muse_apps_vm request. Match the working call shape
        // exactly: a daemon that keys writes to the app identity is the
        // remaining candidate for the v1 refusals (see the callback
        // comment above for what v1's log could not tell us).
        char req_id[40];
        snprintf(req_id, sizeof(req_id), "muse-%08" PRIx32 "-%08" PRIx32,
                 esp_random(), esp_random());
        const char *headers[] = {"x-request-id", req_id,
                                 "x-app-id", "hatch-web",
                                 "Accept", "application/json",
                                 "Content-Type", "application/json", NULL};
        intptr_t token = reply_claim(ev.seq);
        if (token < 0) {
            ESP_LOGW(TAG, "press seq %lu: no free daemon stream (counts kept)",
                     (unsigned long)ev.seq);
            free(body);
            continue;
        }
        int64_t id = noise_ctrl_req_open("POST", "/fs/write", headers, false,
                                         on_daemon_frame,
                                         (void *)token);
        if (!id) {
            ESP_LOGW(TAG, "press seq %lu: daemon request refused (counts kept)",
                     (unsigned long)ev.seq);
            free(body);
            reply_release(token);
            continue;
        }
        bool sent = noise_ctrl_req_send(id, body, strlen(body), true, SEND_WAIT_MS);
        free(body);
        if (!sent) {
            ESP_LOGW(TAG, "press seq %lu: daemon send failed (counts kept)",
                     (unsigned long)ev.seq);
            noise_ctrl_req_cancel(id);
            // Cancel clears the stream without invoking the callback,
            // so release the slot here; reply_release() is generation
            // checked, so a callback that already released it is safe.
            reply_release(token);
        }
        // Otherwise the callback fires on the session task when the
        // reply lands and releases the slot; the next queued press is
        // sent only after this one was queued, so presses stay in order.
    }
}

static void record_press(const char *direction) {
    press_event_t ev;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_seq++;
    if (strcmp(direction, "prev") == 0) {
        s_left_count++;
    } else {
        s_right_count++;
    }
    s_last_direction = direction;
    s_last_press_uptime_ms = esp_timer_get_time() / 1000;
    ev.direction = direction;
    ev.seq = s_seq;
    ev.uptime_ms = s_last_press_uptime_ms;
    ev.epoch = time(NULL);
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "%s pressed (seq %lu)", direction, (unsigned long)ev.seq);
    if (xQueueSend(s_press_q, &ev, 0) != pdTRUE) {
        // Queue full (16 un-sent presses): the counts above are still
        // kept and buttons.read still reports them, so the press is
        // not lost, only its file signal is.
        ESP_LOGW(TAG, "press queue full, seq %lu file signal dropped (counts kept)",
                 (unsigned long)ev.seq);
    }
}

static void poll_task(void *arg) {
    (void)arg;
    for (;;) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (reterminal_button_step(&s_left_state,
                                   gpio_get_level(BTN_LEFT_GPIO) == 0, now_ms)) {
            record_press("prev");
        }
        if (reterminal_button_step(&s_right_state,
                                   gpio_get_level(BTN_RIGHT_GPIO) == 0, now_ms)) {
            record_press("next");
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

void reterminal_buttons_init(void) {
    reterminal_button_state_init(&s_left_state);
    reterminal_button_state_init(&s_right_state);
    s_lock = xSemaphoreCreateMutex();
    s_press_q = xQueueCreate(PRESS_QUEUE_LEN, sizeof(press_event_t));
    if (!s_lock || !s_press_q) {
        ESP_LOGE(TAG, "init failed: out of memory");
        return;
    }
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << BTN_LEFT_GPIO) | (1ULL << BTN_RIGHT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&cfg) != ESP_OK) {
        ESP_LOGE(TAG, "gpio config failed for GPIO4/GPIO5");
        return;
    }
    // No GPIO wake is configured here: light sleep (v3,
    // reterminal_power.c) wakes on Wi-Fi beacons and timers, and the
    // buttons are polled, not interrupt-driven, so they cannot wake
    // the chip. With polling off (the v3 default) a press does
    // nothing; with polling on, a press is noticed at the next 20 ms
    // poll. The interrupt-based path is the v4 pinyin toggle
    // (reterminal_pinyin.c, HOMEHUB_RETERMINAL_PINYIN), which
    // configures GPIO4/GPIO5 as interrupt wake sources; it and the
    // poll task are mutually exclusive at build time.
#if CONFIG_HOMEHUB_RETERMINAL_BUTTONS_POLL
    xTaskCreate(poll_task, "btn_lr", 4096, NULL, 2, NULL);
#else
    // v3: polling is off by default — a task waking every 20 ms caps
    // automatic light sleep at 20 ms bursts (see reterminal_power.c).
    // The sender task still runs: it blocks on the press queue, so it
    // costs no wakeups, and re-enabling the poll option restores the
    // full path without other changes. buttons.read keeps answering,
    // with zero counts.
    ESP_LOGI(TAG, "white button polling off (HOMEHUB_RETERMINAL_BUTTONS_POLL=n): buttons.read answers zero counts");
#endif
    xTaskCreate(sender_task, "btn_send", 4096, NULL, 2, NULL);
    ESP_LOGI(TAG, "white buttons ready (GPIO5 left=prev, GPIO4 right=next)");
}

cJSON *reterminal_buttons_command(cJSON *params) {
    bool ack = true;
    if (params) {
        cJSON *ack_item = cJSON_GetObjectItem(params, "ack");
        if (cJSON_IsBool(ack_item)) ack = cJSON_IsTrue(ack_item);
    }
    // v2: counts live under "payload", like every other command
    // (reterminal_sht4x_command's readings_result, sensecap_sensors,
    // battery.read in app.c). v1 put them at the top level, and Muse's
    // device.invoke wrapper only surfaces "payload", so a v1
    // buttons.read came back as bare {"ok":true} with the counts
    // dropped. Success is {"ok":true,"payload":{...}}; the error shape
    // is unchanged (NULL only on allocation failure, as before).
    cJSON *result = cJSON_CreateObject();
    cJSON *payload = cJSON_CreateObject();
    if (!result || !payload) {
        cJSON_Delete(result);
        cJSON_Delete(payload);
        return NULL;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    cJSON_AddBoolToObject(result, "ok", true);
    cJSON_AddNumberToObject(payload, "left_count", s_left_count);
    cJSON_AddNumberToObject(payload, "right_count", s_right_count);
    if (s_last_direction) {
        cJSON_AddStringToObject(payload, "last_direction", s_last_direction);
    } else {
        cJSON_AddNullToObject(payload, "last_direction");
    }
    cJSON_AddNumberToObject(payload, "last_press_uptime_ms", s_last_press_uptime_ms);
    cJSON_AddNumberToObject(payload, "seq", s_seq);
    cJSON_AddBoolToObject(payload, "acked", ack);
    cJSON_AddItemToObject(result, "payload", payload);
    if (ack) {
        s_left_count = 0;
        s_right_count = 0;
    }
    xSemaphoreGive(s_lock);
    return result;
}
