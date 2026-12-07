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

// Two-image pinyin toggle for the reTerminal E1001/E1002 (v4).
//
// The device keeps the current character as two 800x480 JPEGs in a
// dedicated flash partition ("pinyin", 256 KB, partitions_reterminal.csv):
// slot 0 is the character without pinyin, slot 1 the same character
// with pinyin. The kids look at the no-pinyin image first; a
// white-button press shows the pinyin image, the next press hides it
// again. Only the current character's pair is stored (~100 KB); all
// 1,000 characters stay in the app / Google Drive, and Muse sends a
// new pair when the character changes, so no SD card is needed.
//
// How Muse drives it (see also the README v4 section):
//   pinyin.save {"slot":"without"|"with","path":"workspace/...jpg"}
//       Fetch the JPEG from the VM over the daemon GET /fs/raw path
//       (the same transport display.draw_file uses) and store it in
//       the slot. Async: returns {"_async":true} at once, result later.
//   pinyin.show {"slot":"without"|"with"}
//       Draw the stored image. Async, same shape.
//   pinyin.toggle {}
//       Flip to the other stored image. Async, same shape.
//   pinyin.status {}
//       Synchronous: which slots hold a valid image, their byte
//       counts, and which slot is shown.
// A new character is: save "without", save "with", show "without".
// The display then starts on the no-pinyin image, as the kids need.
//
// Battery: the toggle is interrupt-only. GPIO4/GPIO5 are GPIO interrupt
// wake sources from light sleep (esp_sleep_enable_gpio_wakeup), and a
// dedicated draw task blocks on a queue until a press arrives. There
// is no polling task anywhere in this module — a poll loop is what v3
// removed to get the battery fix (~0.34%/hour, ~12 days per charge),
// and re-adding one would undo it. A press costs one wake, one flash
// read and one e-paper refresh, then the chip sleeps again. The
// Kconfig option is mutually exclusive with
// HOMEHUB_RETERMINAL_BUTTONS_POLL for the same reason.
//
// v4.1: the draw task holds ESP_PM_NO_LIGHT_SLEEP (and
// ESP_PM_CPU_FREQ_MAX) for the whole draw. v4 did not, and both
// button-path draws hit the panel's 10 s BUSY timeout while
// network-path draws took ~2.3 s: the refresh started while power
// management was still cycling the chip in and out of light sleep
// after the GPIO wake, and the controller held BUSY low for the whole
// timeout. The locks are held only for the ~2 s draw, a few times a
// day, so the v3 battery figure is untouched. A failed refresh is
// also retried once, and the refresh error now propagates (v4
// swallowed it and logged a false success), so a failed draw reports
// "refresh_failed" and never moves the shown slot.
//
// Storage: each slot starts with a 16-byte header (magic, version,
// slot id, image length, CRC32 of the image; see
// reterminal_pinyin_logic.h). A slot is only trusted when the header
// checks out and the CRC of the stored bytes matches, so a save
// interrupted by a power cut leaves an honestly empty slot instead of
// a torn image. The header is written last, after the image bytes.
// Which slot is shown is kept in NVS ("pinyin" namespace, "shown"
// key), so it survives a reboot and still matches the e-paper, which
// keeps its picture without power. The green button (GPIO3,
// pairing/wake/reset) is untouched.

#include "reterminal_pinyin.h"

#include "reterminal_pinyin_logic.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#if CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "esp_sleep.h"
#include "esp_timer.h"
#include "image_fetch.h"
#include "led_status.h"
#include "noise_control.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
// The P4's ROM has no TJpgDec; it decodes with the JPEG peripheral
// instead (same condition as main/image_fetch.c). The reTerminal
// boards are ESP32-S3, so they take the TJpgDec branch below; the
// peripheral branch reports "unsupported" rather than pretending.
#define PINYIN_JPEG_PERIPHERAL (CONFIG_SOC_JPEG_DECODE_SUPPORTED && !CONFIG_ESP_ROM_HAS_JPEG_DECODE)
#if PINYIN_JPEG_PERIPHERAL
#include "driver/jpeg_decode.h"
#else
#include "rom/tjpgd.h"
#endif

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "link.pinyin";

// Seeed reTerminal E series: GPIO3 green, GPIO4 right white,
// GPIO5 left white, all active-low with an internal pull-up.
#define PINYIN_LEFT_GPIO GPIO_NUM_5
#define PINYIN_RIGHT_GPIO GPIO_NUM_4

// Partition (partitions_reterminal.csv): type data, subtype 0x42
// (0x40/0x41 are prod_data/prod_bak in the same table), 256 KB at
// 0x500000 — past prod_bak (ends 0x422000), inside the declared
// 16 MB flash, and moving no existing partition, so flashing the new
// table rewrites only the table sector and keeps pairing/Wi-Fi (NVS).
#define PINYIN_PARTITION_LABEL "pinyin"
#define PINYIN_PARTITION_SUBTYPE 0x42
#define PINYIN_FLASH_SECTOR_BYTES 4096

// NVS: which slot is shown now (0 = without, 1 = with).
#define PINYIN_NVS_NAMESPACE "pinyin"
#define PINYIN_NVS_SHOWN_KEY "shown"

// A save may take a few seconds (48 KB in range requests, plus a
// flash erase); the fetch gives up after this long.
#define PINYIN_SAVE_DEADLINE_MS 60000
#define PINYIN_FETCH_POLL_MS 20
// The VM answers GET /fs/raw with this prefix; the path is
// percent-encoded the same way image_fetch.c does it.
#define PINYIN_VM_PREFIX "/fs/raw/"

// Draw / save tasks. The draw task decodes JPEGs (3 KB decoder pool
// plus locals); the save task runs the daemon fetch loop.
#define PINYIN_TASK_STACK 8192
#define PINYIN_DRAW_QUEUE_LEN 4
#define PINYIN_SAVE_QUEUE_LEN 2

// Work pool for the ROM JPEG decoder, the size its documentation asks
// for (same as image_fetch.c).
#define PINYIN_JPEG_POOL_BYTES 3100
// Largest block the decoder emits: a 16x16 MCU.
#define PINYIN_JPEG_MCU_PIXELS (16 * 16)

typedef struct {
    noise_ctrl_session_generation_t session_generation;
    char request_id[64];
} pinyin_async_ctx_t;

typedef struct {
    bool saved;
    uint32_t len;
    uint32_t crc;
} pinyin_slot_info_t;

static const esp_partition_t *s_part;
static bool s_available;
static SemaphoreHandle_t s_lock;        // guards s_toggle / s_slots
static SemaphoreHandle_t s_flash_lock;  // serialises flash erase/write vs read
// Shown starts at -1 (nothing stored) even if init never runs, so a
// status call before init still reports shown: null.
static pinyin_toggle_state_t s_toggle = {.shown = -1, .last_toggle_ms = -1};
static pinyin_slot_info_t s_slots[PINYIN_SLOT_COUNT];
static nvs_handle_t s_nvs;
static bool s_nvs_open;

// v4.1: power-management locks held for the whole draw (see
// pinyin_pm_acquire). Created once in reterminal_pinyin_init; NULL
// when power management is off or creation failed, in which case
// draws run unlocked exactly as v4 did.
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_draw_lock;       // ESP_PM_NO_LIGHT_SLEEP
static esp_pm_lock_handle_t s_draw_freq_lock;  // ESP_PM_CPU_FREQ_MAX
#endif

// ---- Small helpers -----------------------------------------------------

static const char *pinyin_slot_name(int slot) {
    return slot == PINYIN_SLOT_WITH ? "with" : "without";
}

static bool pinyin_slot_from_name(const char *name, int *slot) {
    if (!name) return false;
    if (strcmp(name, "without") == 0) {
        *slot = PINYIN_SLOT_WITHOUT;
        return true;
    }
    if (strcmp(name, "with") == 0) {
        *slot = PINYIN_SLOT_WITH;
        return true;
    }
    return false;
}

// v4.1: hold the chip out of light sleep (and at full CPU speed) for
// the whole draw. A button press wakes the chip from light sleep via
// GPIO, and the draw task can start while power management is still
// cycling the chip in and out of sleep between the draw's vTaskDelay
// waits; the e-paper refresh then times out on the panel BUSY line
// (v4: both button-path draws took ~10.6 s, the 10 s BUSY timeout,
// while network-path draws took ~2.3 s). The network path never hit
// it because Wi-Fi activity had already brought the chip fully awake.
// No-op when the locks were not created.
#if CONFIG_PM_ENABLE
static void pinyin_pm_acquire(void) {
    if (s_draw_lock) esp_pm_lock_acquire(s_draw_lock);
    if (s_draw_freq_lock) esp_pm_lock_acquire(s_draw_freq_lock);
}

static void pinyin_pm_release(void) {
    if (s_draw_freq_lock) esp_pm_lock_release(s_draw_freq_lock);
    if (s_draw_lock) esp_pm_lock_release(s_draw_lock);
}
#else
static void pinyin_pm_acquire(void) {}
static void pinyin_pm_release(void) {}
#endif

static cJSON *pinyin_error(const char *code, const char *message) {
    cJSON *result = cJSON_CreateObject();
    if (!result) return NULL;
    cJSON_AddBoolToObject(result, "ok", false);
    cJSON *error = cJSON_AddObjectToObject(result, "error");
    if (!error) {
        cJSON_Delete(result);
        return NULL;
    }
    cJSON_AddStringToObject(error, "code", code);
    cJSON_AddStringToObject(error, "message", message);
    return result;
}

// Deliver an async command's result, then free its context. The
// caller owns the cJSON result; this sends it and frees the ctx only.
// A NULL result (allocation failure while building it) is replaced
// with an out-of-memory error, so the caller always gets an answer.
static void pinyin_deliver(pinyin_async_ctx_t *ctx, cJSON *result) {
    if (!ctx) {
        cJSON_Delete(result);
        return;
    }
    if (!result) result = pinyin_error("out_of_memory", "out of memory");
    noise_ctrl_send_command_result(ctx->session_generation, ctx->request_id, result);
    free(ctx);
}

static pinyin_async_ctx_t *pinyin_async_ctx(const char *request_id,
                                            noise_ctrl_session_generation_t gen) {
    pinyin_async_ctx_t *ctx = calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;
    ctx->session_generation = gen;
    strncpy(ctx->request_id, request_id ? request_id : "", sizeof(ctx->request_id) - 1);
    return ctx;
}

static cJSON *pinyin_async_result(void) {
    cJSON *result = cJSON_CreateObject();
    if (result) cJSON_AddBoolToObject(result, "_async", true);
    return result;
}

// Remember which slot is shown, in NVS so it survives a reboot and
// still matches the e-paper (which keeps its picture without power).
// A failed persist only logs: the RAM state stays right for this boot.
static void pinyin_persist_shown(int slot) {
    if (!s_nvs_open) return;
    if (nvs_set_u8(s_nvs, PINYIN_NVS_SHOWN_KEY, (uint8_t)slot) != ESP_OK) {
        ESP_LOGW(TAG, "shown not persisted: set failed");
        return;
    }
    esp_err_t err = nvs_commit(s_nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "shown not persisted: %s", esp_err_to_name(err));
    }
}

// ---- Flash slots -------------------------------------------------------

// Load and validate a stored image into PSRAM. NULL on success, or a
// short error code: "not_saved" (no valid header/CRC), "flash_error",
// "out_of_memory".
static const char *pinyin_load_slot(int slot, uint8_t **out, size_t *out_len) {
    uint8_t raw[PINYIN_HEADER_BYTES];
    xSemaphoreTake(s_flash_lock, portMAX_DELAY);
    esp_err_t err = esp_partition_read(s_part, pinyin_slot_offset(slot), raw, sizeof(raw));
    if (err != ESP_OK) {
        xSemaphoreGive(s_flash_lock);
        return "flash_error";
    }
    pinyin_header_t hdr;
    if (!pinyin_header_parse(raw, (uint8_t)slot, &hdr)) {
        xSemaphoreGive(s_flash_lock);
        return "not_saved";
    }
    uint8_t *image = heap_caps_malloc(hdr.len, MALLOC_CAP_SPIRAM);
    if (!image) {
        xSemaphoreGive(s_flash_lock);
        return "out_of_memory";
    }
    err = esp_partition_read(s_part, pinyin_slot_offset(slot) + PINYIN_HEADER_BYTES,
                             image, hdr.len);
    xSemaphoreGive(s_flash_lock);
    if (err != ESP_OK) {
        free(image);
        return "flash_error";
    }
    if (pinyin_crc32(image, hdr.len) != hdr.crc) {
        free(image);
        return "not_saved";
    }
    *out = image;
    *out_len = hdr.len;
    return NULL;
}

// Store an image in a slot: erase the sectors it needs, write the
// image, then the header last, so a power cut mid-save leaves an
// honestly empty slot (the header still says the old image, or
// nothing at all) instead of a torn one. Verifies by loading it back
// through the same validation boot uses. Returns NULL on success, or
// "flash_error" / "flash_verify_failed".
static const char *pinyin_store_slot(int slot, const uint8_t *image, size_t len) {
    uint8_t hdr[PINYIN_HEADER_BYTES];
    pinyin_header_pack(hdr, (uint8_t)slot, (uint32_t)len, pinyin_crc32(image, len));
    size_t total = PINYIN_HEADER_BYTES + len;
    size_t erase_len = (total + PINYIN_FLASH_SECTOR_BYTES - 1) &
                       ~(PINYIN_FLASH_SECTOR_BYTES - 1);
    xSemaphoreTake(s_flash_lock, portMAX_DELAY);
    esp_err_t err = esp_partition_erase_range(s_part, pinyin_slot_offset(slot), erase_len);
    if (err == ESP_OK) {
        // esp_partition_write takes 4-byte-aligned sizes: write the
        // bulk, then the tail (if any) padded with a zeroed word.
        // The header records the true length, so the padding is never
        // read back.
        size_t aligned = len & ~(size_t)3;
        if (aligned) {
            err = esp_partition_write(s_part, pinyin_slot_offset(slot) + PINYIN_HEADER_BYTES,
                                      image, aligned);
        }
        if (err == ESP_OK && len > aligned) {
            uint8_t tail[4] = {0, 0, 0, 0};
            memcpy(tail, image + aligned, len - aligned);
            err = esp_partition_write(s_part,
                                      pinyin_slot_offset(slot) + PINYIN_HEADER_BYTES + aligned,
                                      tail, sizeof(tail));
        }
    }
    if (err == ESP_OK) {
        err = esp_partition_write(s_part, pinyin_slot_offset(slot), hdr, sizeof(hdr));
    }
    xSemaphoreGive(s_flash_lock);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "slot %s: flash write failed: %s", pinyin_slot_name(slot),
                 esp_err_to_name(err));
        return "flash_error";
    }
    uint8_t *check = NULL;
    size_t check_len = 0;
    const char *verr = pinyin_load_slot(slot, &check, &check_len);
    free(check);
    if (verr || check_len != len) {
        ESP_LOGW(TAG, "slot %s: stored image failed verification", pinyin_slot_name(slot));
        return "flash_verify_failed";
    }
    return NULL;
}

// ---- Fetching a JPEG from the VM ---------------------------------------

// The daemon answers GET /fs/raw/<percent-encoded path> with the file
// (same transport display.draw_file uses, via image_fetch's
// vm_request_path; copied here so that file stays untouched).
static char *pinyin_vm_request_path(const char *path) {
    const char *hex = "0123456789ABCDEF";
    size_t need = strlen(PINYIN_VM_PREFIX) + 1;
    for (const char *p = path; *p; p++) {
        unsigned char c = (unsigned char)*p;
        need += (c < 0x21 || c == '%' || c == '?' || c == '#' || c == '+' ||
                 (c >= 0x7F && c < 0xA0) || c == 0x7F)
                ? 3 : 1;
    }
    char *url = malloc(need);
    if (!url) return NULL;
    char *o = url;
    o += strlen(PINYIN_VM_PREFIX);
    memcpy(url, PINYIN_VM_PREFIX, strlen(PINYIN_VM_PREFIX));
    for (const char *p = path; *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c < 0x21 || c == '%' || c == '?' || c == '#' || c == '+' ||
            (c >= 0x7F && c < 0xA0) || c == 0x7F) {
            *o++ = '%';
            *o++ = hex[(c >> 4) & 0xF];
            *o++ = hex[c & 0xF];
        } else {
            *o++ = (char)c;
        }
    }
    *o = '\0';
    return url;
}

// Reply slot for one range request; a generation counter drops late
// frames from a cancelled request, the same guard image_fetch.c uses.
typedef struct {
    SemaphoreHandle_t lock;
    uint32_t gen;
    uint8_t *buf;  // caller-owned range buffer, one max_body chunk
    size_t cap, len;
    int status;
    bool done, complete, too_large;
} pinyin_fetch_reply_t;

static pinyin_fetch_reply_t s_fetch;

static bool pinyin_fetch_done(void) {
    bool done;
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    done = s_fetch.done;
    xSemaphoreGive(s_fetch.lock);
    return done;
}

static void pinyin_fetch_on_frame(void *ctx, int status, const uint8_t *data,
                                  size_t len, bool end) {
    uint32_t gen = (uint32_t)(uintptr_t)ctx;
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    if (gen == s_fetch.gen && !s_fetch.done) {
        if (status) s_fetch.status = status;
        // Only a 206's body is the range, or a 200's the whole file.
        bool ok = true;
        if (len && (s_fetch.status == 200 || s_fetch.status == 206)) {
            if (len > s_fetch.cap - s_fetch.len) {
                s_fetch.too_large = true;
                ok = false;
            } else {
                memcpy(s_fetch.buf + s_fetch.len, data, len);
                s_fetch.len += len;
            }
        }
        s_fetch.complete = end && status >= 0 && ok;
        s_fetch.done = end || status < 0 || !ok;
    }
    xSemaphoreGive(s_fetch.lock);
}

typedef struct {
    size_t len;
    int status;
    bool complete, too_large, not_sent;
} pinyin_range_t;

// Fetch one byte range of the file. Returns true only when the range
// arrived complete; otherwise `out` says why not.
static bool pinyin_fetch_range(const char *url, size_t offset, pinyin_range_t *out,
                               int64_t deadline_us) {
    memset(out, 0, sizeof(*out));
    char range[48];
    snprintf(range, sizeof(range), "bytes=%u-%u", (unsigned)offset,
             (unsigned)(offset + s_fetch.cap - 1));
    const char *headers[] = {"Range", range, NULL};
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    uint32_t token = ++s_fetch.gen;
    s_fetch.len = 0;
    s_fetch.status = 0;
    s_fetch.done = s_fetch.complete = s_fetch.too_large = false;
    xSemaphoreGive(s_fetch.lock);
    int64_t id = noise_ctrl_req_open("GET", url, headers, true,
                                     pinyin_fetch_on_frame, (void *)(uintptr_t)token);
    while (id && !pinyin_fetch_done()) {
        if (esp_timer_get_time() >= deadline_us) break;
        vTaskDelay(pdMS_TO_TICKS(PINYIN_FETCH_POLL_MS));
    }
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    s_fetch.gen++;  // drop late frames from this request
    out->len = s_fetch.len;
    out->status = s_fetch.status;
    out->complete = s_fetch.complete;
    out->too_large = s_fetch.too_large;
    xSemaphoreGive(s_fetch.lock);
    out->not_sent = !id;
    if (id && !out->complete) noise_ctrl_req_cancel(id);
    return out->complete;
}

// Fetch a whole JPEG from the VM into PSRAM, in max_body-sized
// ranges (the display.draw_file pattern). NULL on success, or a
// short error code: "download_failed", "download_timed_out",
// "too_large", "empty_file", "out_of_memory".
static const char *pinyin_fetch_file(const char *path, uint8_t **out, size_t *out_len,
                                     int64_t deadline_us) {
    char *url = pinyin_vm_request_path(path);
    if (!url) return "out_of_memory";
    size_t chunk = noise_ctrl_req_max_body();
    uint8_t *range_buf = heap_caps_malloc(chunk, MALLOC_CAP_SPIRAM);
    if (!range_buf) {
        free(url);
        return "out_of_memory";
    }
    size_t cap = chunk * 2, len = 0;
    uint8_t *image = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
    if (!image) {
        free(range_buf);
        free(url);
        return "out_of_memory";
    }
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    s_fetch.buf = range_buf;
    s_fetch.cap = chunk;
    xSemaphoreGive(s_fetch.lock);
    size_t offset = 0;
    bool eof = false;
    const char *err = NULL;
    while (!err && !eof) {
        pinyin_range_t r;
        pinyin_fetch_range(url, offset, &r, deadline_us);
        if (!r.complete) {
            ESP_LOGW(TAG, "fetch failed at offset %zu: status %d%s%s", offset, r.status,
                     r.not_sent ? ", not sent" : "",
                     r.too_large ? ", frame larger than asked for" : "");
            // Not sent (session down), dropped, refused, or a frame
            // larger than asked for: all read as a failed download;
            // only a blown deadline is its own error.
            err = esp_timer_get_time() >= deadline_us ? "download_timed_out"
                                                      : "download_failed";
            break;
        }
        if (r.status == 416) {
            eof = true;  // daemon has no more bytes
            break;
        }
        if (r.status != 206 && !(r.status == 200 && offset == 0)) {
            err = "download_failed";
            break;
        }
        if (len + r.len > PINYIN_MAX_IMAGE_BYTES) {
            err = "too_large";
            break;
        }
        if (len + r.len > cap) {
            size_t new_cap = cap * 2;
            uint8_t *grown = heap_caps_realloc(image, new_cap, MALLOC_CAP_SPIRAM);
            if (!grown) {
                err = "out_of_memory";
                break;
            }
            image = grown;
            cap = new_cap;
        }
        memcpy(image + len, range_buf, r.len);
        len += r.len;
        offset += r.len;
        if (r.status == 200 || r.len < chunk) eof = true;
    }
    free(range_buf);
    free(url);
    xSemaphoreTake(s_fetch.lock, portMAX_DELAY);
    s_fetch.buf = NULL;
    xSemaphoreGive(s_fetch.lock);
    if (err) {
        free(image);
        return err;
    }
    if (len == 0) {
        free(image);
        return "empty_file";
    }
    *out = image;
    *out_len = len;
    return NULL;
}

// ---- Drawing a stored image --------------------------------------------

// Memory-backed JPEG source for the ROM decoder; same in/out shape as
// image_fetch.c, but reading from a RAM buffer instead of the ring.
// Only on the TJpgDec branch: the P4 peripheral branch has no use
// for these (it reports "unsupported" instead).
#if !PINYIN_JPEG_PERIPHERAL
typedef struct {
    const uint8_t *data;
    size_t len, pos;
    int x0, y0;
    uint16_t *mcu;
} pinyin_jpeg_src_t;

static UINT pinyin_jpeg_in(JDEC *jd, BYTE *buf, UINT len) {
    pinyin_jpeg_src_t *src = jd->device;
    size_t avail = src->len - src->pos;
    if (len > avail) len = (UINT)avail;
    if (buf) memcpy(buf, src->data + src->pos, len);
    src->pos += len;
    return len;
}

static UINT pinyin_jpeg_out(JDEC *jd, void *bitmap, JRECT *rect) {
    pinyin_jpeg_src_t *src = jd->device;
    int w = rect->right - rect->left + 1;
    int h = rect->bottom - rect->top + 1;
    const uint8_t *rgb = bitmap;
    for (int i = 0; i < w * h; i++, rgb += 3) {
        // RGB888 to RGB565, byte-swapped for the UC8179 (same as
        // image_fetch.c's jpeg_out).
        uint16_t px = ((rgb[0] & 0xF8) << 8) | ((rgb[1] & 0xFC) << 3) | (rgb[2] >> 3);
        src->mcu[i] = (uint16_t)((px >> 8) | (px << 8));
    }
    return led_status_draw_rect(src->x0 + rect->left, src->y0 + rect->top, w, h, src->mcu)
               ? 1
               : 0;
}
#endif  // !PINYIN_JPEG_PERIPHERAL

// Decode one stored JPEG onto the e-paper (centred, downscaled only
// if it is larger than the panel). Returns NULL on success, or
// "invalid_image" / "unsupported" / "out_of_memory" / "no_display".
static const char *pinyin_draw_jpeg(const uint8_t *jpeg, size_t len, int *out_w,
                                    int *out_h) {
#if PINYIN_JPEG_PERIPHERAL
    (void)jpeg;
    (void)len;
    (void)out_w;
    (void)out_h;
    // The P4 decodes with the JPEG peripheral; that path is not
    // implemented here, so a board that takes it reports unsupported
    // instead of drawing garbage.
    return "unsupported";
#else
    int width, height;
    if (!led_status_display_info(&width, &height)) return "no_display";
    void *pool = malloc(PINYIN_JPEG_POOL_BYTES);
    if (!pool) return "out_of_memory";
    uint16_t *mcu = malloc(PINYIN_JPEG_MCU_PIXELS * sizeof(uint16_t));
    if (!mcu) {
        free(pool);
        return "out_of_memory";
    }
    const char *err = NULL;
    pinyin_jpeg_src_t src = {.data = jpeg, .len = len, .pos = 0, .mcu = mcu};
    JDEC jd;
    JRESULT rc = jd_prepare(&jd, pinyin_jpeg_in, pool, PINYIN_JPEG_POOL_BYTES, &src);
    if (rc == JDR_OK) {
        // Downscale by powers of two until it fits (same as
        // image_fetch.c); 800x480 at 1:1 needs no scaling.
        uint8_t scale = 0;
        while (scale < 3 &&
               ((int)(jd.width >> scale) > width || (int)(jd.height >> scale) > height)) {
            scale++;
        }
        int w = jd.width >> scale, h = jd.height >> scale;
        *out_w = w;
        *out_h = h;
        if (w > width || h > height) {
            err = "invalid_image";
        } else {
            src.x0 = (width - w) / 2;
            src.y0 = 0;
            rc = jd_decomp(&jd, pinyin_jpeg_out, scale);
        }
    }
    if (!err && rc != JDR_OK) {
        err = rc == JDR_INP   ? "invalid_image"  // image read failed
              : rc == JDR_INTR ? "invalid_image"  // display write failed
              : rc == JDR_FMT3 ? "invalid_image"  // progressive JPEG
              : "invalid_image";
    }
    free(mcu);
    free(pool);
    return err;
#endif
}

// Decode one stored slot onto the canvas and refresh the e-paper.
// Returns NULL on success, or a short error code. The refresh error
// is now checked (v4 called led_status_draw_done() and ignored its
// void return, so a timed-out refresh was logged as "showing X" and
// the shown slot moved even though the screen never changed).
static const char *pinyin_refresh_slot(int slot, int *out_w, int *out_h,
                                       size_t *out_len) {
    uint8_t *jpeg = NULL;
    size_t len = 0;
    const char *err = pinyin_load_slot(slot, &jpeg, &len);
    int w = 0, h = 0;
    if (!err) err = pinyin_draw_jpeg(jpeg, len, &w, &h);
    if (!err) {
        // A refresh is only attempted when the decode actually drew:
        // draw_done refreshes only when the canvas changed, and the
        // retry below re-decodes so the canvas is dirty again (the
        // first attempt already cleared the dirty flag).
        esp_err_t derr = led_status_draw_done();
        if (derr != ESP_OK) err = "refresh_failed";
    }
    free(jpeg);
    if (!err) {
        *out_w = w;
        *out_h = h;
        *out_len = len;
    }
    return err;
}

// Draw a stored slot onto the e-paper, serialised with
// display.draw_file through image_fetch_claim(). Returns the outcome
// with the drawn size and the draw time in ms. Holds the PM locks
// for the whole draw (v4.1) and retries a failed refresh once.
typedef struct {
    bool ok;
    const char *code;  // short error code when !ok
    int width, height;
    size_t bytes;
    int ms;
} pinyin_draw_outcome_t;

static pinyin_draw_outcome_t pinyin_draw_slot(int slot) {
    pinyin_draw_outcome_t r = {.ok = false, .code = "draw_failed", .bytes = 0, .ms = 0};
    int64_t start = esp_timer_get_time();
    pinyin_pm_acquire();
    bool claimed = false;
    for (int i = 0; i < 20 && !claimed; i++) {
        claimed = image_fetch_claim();
        if (!claimed) vTaskDelay(pdMS_TO_TICKS(100));
    }
    const char *err = NULL;
    int w = 0, h = 0;
    size_t len = 0;
    if (!claimed) {
        err = "busy";
    } else {
        for (int attempt = 0; attempt < PINYIN_DRAW_MAX_ATTEMPTS; attempt++) {
            err = pinyin_refresh_slot(slot, &w, &h, &len);
            if (!err) break;
            // Only a failed refresh is worth retrying: by the second
            // attempt the chip is fully awake and the panel gets a
            // fresh reset. A bad image or an empty slot fails the
            // same way twice.
            if (!pinyin_draw_retry_allowed(err, attempt)) break;
            ESP_LOGW(TAG, "draw %s attempt %d refresh failed, retrying",
                     pinyin_slot_name(slot), attempt);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        image_fetch_release();
    }
    r.ms = (int)((esp_timer_get_time() - start) / 1000);
    pinyin_pm_release();
    if (err) {
        // pinyin_load_slot / pinyin_draw_jpeg already return short
        // codes; a failed refresh returns "refresh_failed".
        r.code = err;
        return r;
    }
    r.ok = true;
    r.width = w;
    r.height = h;
    r.bytes = len;
    return r;
}

// ---- Draw task: button presses and pinyin.show -------------------------

#define PINYIN_REQ_TOGGLE 0
#define PINYIN_REQ_SHOW 1

typedef struct {
    int kind;
    int slot;  // PINYIN_REQ_SHOW only
    int64_t at_ms;
    pinyin_async_ctx_t *ctx;
} pinyin_draw_req_t;

static QueueHandle_t s_draw_q;

static cJSON *pinyin_draw_result(int slot, const pinyin_draw_outcome_t *r) {
    cJSON *result = cJSON_CreateObject();
    if (!result) return NULL;
    if (r->ok) {
        cJSON_AddBoolToObject(result, "ok", true);
        cJSON *payload = cJSON_CreateObject();
        if (!payload) {
            cJSON_Delete(result);
            return NULL;
        }
        cJSON_AddStringToObject(payload, "shown", pinyin_slot_name(slot));
        cJSON_AddNumberToObject(payload, "bytes", (double)r->bytes);
        cJSON_AddNumberToObject(payload, "width", (double)r->width);
        cJSON_AddNumberToObject(payload, "height", (double)r->height);
        cJSON_AddNumberToObject(payload, "ms", (double)r->ms);
        cJSON_AddItemToObject(result, "payload", payload);
        return result;
    }
    return pinyin_error(r->code, "could not draw the stored image");
}

static void pinyin_draw_task(void *arg) {
    (void)arg;
    pinyin_draw_req_t req;
    for (;;) {
        if (xQueueReceive(s_draw_q, &req, portMAX_DELAY) != pdTRUE) continue;
        int target = -1;
        int64_t press_ms = 0;
        if (req.kind == PINYIN_REQ_TOGGLE) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            target = pinyin_toggle_target(&s_toggle, req.at_ms);
            press_ms = req.at_ms;
            // A physical press has no ctx and is simply dropped when
            // ignored; a pinyin.toggle command still needs its async
            // result, so work out why it was ignored before dropping.
            int shown_now = s_toggle.shown;
            bool other_saved = shown_now >= 0 &&
                               s_toggle.saved[pinyin_other_slot(shown_now)];
            xSemaphoreGive(s_lock);
            if (target < 0) {
                if (req.ctx) {
                    pinyin_deliver(
                        req.ctx,
                        pinyin_error(other_saved ? "debounced" : "not_saved",
                                     other_saved
                                         ? "ignored: within 50 ms of the previous toggle"
                                         : "the other image has not been saved yet"));
                }
                continue;  // debounce or nothing saved: drop
            }
        } else {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            bool saved = s_toggle.saved[req.slot];
            xSemaphoreGive(s_lock);
            if (!saved) {
                pinyin_deliver(req.ctx,
                               pinyin_error("not_saved", "that image has not been saved yet"));
                continue;
            }
            target = req.slot;
        }
        pinyin_draw_outcome_t r = pinyin_draw_slot(target);
        if (r.ok) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (req.kind == PINYIN_REQ_TOGGLE) {
                pinyin_toggle_accept(&s_toggle, target, press_ms);
            } else {
                s_toggle.shown = target;
            }
            xSemaphoreGive(s_lock);
            pinyin_persist_shown(target);
            ESP_LOGI(TAG, "showing %s (%zu bytes, %d ms)", pinyin_slot_name(target),
                     r.bytes, r.ms);
        }
        if (req.ctx) pinyin_deliver(req.ctx, pinyin_draw_result(target, &r));
    }
}

// The button ISR: stamp the press time and hand the draw task a toggle
// request. It does nothing else — no debounce loop, no polling, no
// draw from interrupt context.
static void IRAM_ATTR pinyin_isr(void *arg) {
    (void)arg;
    pinyin_draw_req_t req = {.kind = PINYIN_REQ_TOGGLE,
                             .slot = -1,
                             .at_ms = esp_timer_get_time() / 1000,
                             .ctx = NULL};
    BaseType_t higher = pdFALSE;
    if (s_draw_q) xQueueSendFromISR(s_draw_q, &req, &higher);
    portYIELD_FROM_ISR(higher);
}

// ---- Save task: pinyin.save --------------------------------------------

typedef struct {
    int slot;
    char *path;  // heap copy, freed by the save task
    pinyin_async_ctx_t *ctx;
} pinyin_save_req_t;

static QueueHandle_t s_save_q;

static void pinyin_save_task(void *arg) {
    (void)arg;
    pinyin_save_req_t req;
    for (;;) {
        if (xQueueReceive(s_save_q, &req, portMAX_DELAY) != pdTRUE) continue;
        int64_t start = esp_timer_get_time();
        uint8_t *image = NULL;
        size_t len = 0;
        const char *err = pinyin_fetch_file(req.path, &image, &len,
                                            start + PINYIN_SAVE_DEADLINE_MS * 1000LL);
        if (!err && (len < 2 || image[0] != 0xFF || image[1] != 0xD8)) {
            err = "invalid_image";  // not a JPEG
        }
        if (!err) err = pinyin_store_slot(req.slot, image, len);
        size_t saved_len = len;
        // The CRC is computed from the image before it is freed, so
        // the status reply reports the same bytes that were stored.
        uint32_t saved_crc = err ? 0 : pinyin_crc32(image, len);
        free(image);
        int ms = (int)((esp_timer_get_time() - start) / 1000);
        cJSON *result;
        if (!err) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_toggle.saved[req.slot] = true;
            s_slots[req.slot].len = (uint32_t)saved_len;
            s_slots[req.slot].crc = saved_crc;
            xSemaphoreGive(s_lock);
            result = cJSON_CreateObject();
            if (result) {
                cJSON_AddBoolToObject(result, "ok", true);
                cJSON *payload = cJSON_CreateObject();
                if (payload) {
                    cJSON_AddStringToObject(payload, "slot", pinyin_slot_name(req.slot));
                    cJSON_AddNumberToObject(payload, "bytes", (double)saved_len);
                    cJSON_AddNumberToObject(payload, "ms", (double)ms);
                    cJSON_AddItemToObject(result, "payload", payload);
                }
            }
            ESP_LOGI(TAG, "saved %s: %zu bytes in %d ms", pinyin_slot_name(req.slot),
                     saved_len, ms);
        } else {
            result = pinyin_error(err, "could not save the image");
            ESP_LOGW(TAG, "save %s failed: %s", pinyin_slot_name(req.slot), err);
        }
        free(req.path);
        pinyin_deliver(req.ctx, result);
    }
}

// ---- Commands ----------------------------------------------------------

static cJSON *pinyin_status_command(void) {
    // s_lock is NULL only if init failed while creating the mutexes;
    // the state is still safe to read then (zeroed statics, shown -1).
    bool locked = s_lock != NULL;
    if (locked) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool wo_saved = s_toggle.saved[PINYIN_SLOT_WITHOUT];
    size_t wo_len = s_slots[PINYIN_SLOT_WITHOUT].len;
    bool w_saved = s_toggle.saved[PINYIN_SLOT_WITH];
    size_t w_len = s_slots[PINYIN_SLOT_WITH].len;
    int shown = s_toggle.shown;
    if (locked) xSemaphoreGive(s_lock);
    cJSON *result = cJSON_CreateObject();
    if (!result) return NULL;
    cJSON_AddBoolToObject(result, "ok", true);
    cJSON *payload = cJSON_CreateObject();
    if (!payload) {
        cJSON_Delete(result);
        return NULL;
    }
    cJSON_AddBoolToObject(payload, "partition", s_available);
    cJSON *without = cJSON_AddObjectToObject(payload, "without");
    if (without) {
        cJSON_AddBoolToObject(without, "saved", wo_saved);
        cJSON_AddNumberToObject(without, "bytes", (double)wo_len);
    }
    cJSON *with = cJSON_AddObjectToObject(payload, "with");
    if (with) {
        cJSON_AddBoolToObject(with, "saved", w_saved);
        cJSON_AddNumberToObject(with, "bytes", (double)w_len);
    }
    if (shown >= 0) {
        cJSON_AddStringToObject(payload, "shown", pinyin_slot_name(shown));
    } else {
        cJSON_AddNullToObject(payload, "shown");
    }
    cJSON_AddItemToObject(result, "payload", payload);
    return result;
}

static cJSON *pinyin_save_command(cJSON *params, const char *request_id,
                                  noise_ctrl_session_generation_t gen) {
    if (!params) {
        return pinyin_error("missing_param", "slot and path are required");
    }
    cJSON *slot_item = cJSON_GetObjectItem(params, "slot");
    int slot;
    if (!cJSON_IsString(slot_item) || !pinyin_slot_from_name(slot_item->valuestring, &slot)) {
        return pinyin_error("invalid_params",
                            "slot must be \"without\" or \"with\"");
    }
    cJSON *path_item = cJSON_GetObjectItem(params, "path");
    if (!cJSON_IsString(path_item) || !path_item->valuestring[0]) {
        return pinyin_error("missing_param", "path is required");
    }
    pinyin_async_ctx_t *ctx = pinyin_async_ctx(request_id, gen);
    if (!ctx) return pinyin_error("out_of_memory", "out of memory");
    char *path = strdup(path_item->valuestring);
    if (!path) {
        free(ctx);
        return pinyin_error("out_of_memory", "out of memory");
    }
    pinyin_save_req_t req = {.slot = slot, .path = path, .ctx = ctx};
    if (xQueueSend(s_save_q, &req, 0) != pdTRUE) {
        free(path);
        free(ctx);
        return pinyin_error("busy", "another image save is already in progress");
    }
    return pinyin_async_result();
}

static cJSON *pinyin_show_command(cJSON *params, const char *request_id,
                                  noise_ctrl_session_generation_t gen) {
    if (!params) {
        return pinyin_error("missing_param", "slot is required");
    }
    cJSON *slot_item = cJSON_GetObjectItem(params, "slot");
    int slot;
    if (!cJSON_IsString(slot_item) || !pinyin_slot_from_name(slot_item->valuestring, &slot)) {
        return pinyin_error("invalid_params",
                            "slot must be \"without\" or \"with\"");
    }
    pinyin_async_ctx_t *ctx = pinyin_async_ctx(request_id, gen);
    if (!ctx) return pinyin_error("out_of_memory", "out of memory");
    pinyin_draw_req_t req = {.kind = PINYIN_REQ_SHOW,
                             .slot = slot,
                             .at_ms = esp_timer_get_time() / 1000,
                             .ctx = ctx};
    if (xQueueSend(s_draw_q, &req, 0) != pdTRUE) {
        free(ctx);
        return pinyin_error("busy", "a draw is already queued");
    }
    return pinyin_async_result();
}

static cJSON *pinyin_toggle_command(const char *request_id,
                                    noise_ctrl_session_generation_t gen) {
    pinyin_async_ctx_t *ctx = pinyin_async_ctx(request_id, gen);
    if (!ctx) return pinyin_error("out_of_memory", "out of memory");
    pinyin_draw_req_t req = {.kind = PINYIN_REQ_TOGGLE,
                             .slot = -1,
                             .at_ms = esp_timer_get_time() / 1000,
                             .ctx = ctx};
    if (xQueueSend(s_draw_q, &req, 0) != pdTRUE) {
        free(ctx);
        return pinyin_error("busy", "a draw is already queued");
    }
    return pinyin_async_result();
}

cJSON *reterminal_pinyin_command(const char *command, cJSON *params,
                                 const char *request_id,
                                 noise_ctrl_session_generation_t session_generation) {
    if (!s_available) {
        // pinyin.status still answers (partition: false) so Muse can
        // tell the feature is missing instead of timing out.
        if (strcmp(command, "pinyin.status") == 0) return pinyin_status_command();
        return pinyin_error("unavailable",
                            "no pinyin partition on this board; reflash with v4");
    }
    if (strcmp(command, "pinyin.status") == 0) return pinyin_status_command();
    if (strcmp(command, "pinyin.save") == 0) {
        return pinyin_save_command(params, request_id, session_generation);
    }
    if (strcmp(command, "pinyin.show") == 0) {
        return pinyin_show_command(params, request_id, session_generation);
    }
    if (strcmp(command, "pinyin.toggle") == 0) {
        return pinyin_toggle_command(request_id, session_generation);
    }
    return pinyin_error("unknown_command", "unknown pinyin command");
}

// ---- Init --------------------------------------------------------------

// Configure GPIO4/GPIO5 as interrupt wake sources, validate the two
// stored slots, restore which one is shown, and start the draw and
// save tasks. Never aborts boot: on any failure it logs and leaves
// the pinyin.* commands answering "unavailable" (or "partition": false
// for status).
void reterminal_pinyin_init(void) {
    if (s_available) return;
    s_lock = xSemaphoreCreateMutex();
    s_flash_lock = xSemaphoreCreateMutex();
    s_fetch.lock = xSemaphoreCreateMutex();
    s_draw_q = xQueueCreate(PINYIN_DRAW_QUEUE_LEN, sizeof(pinyin_draw_req_t));
    s_save_q = xQueueCreate(PINYIN_SAVE_QUEUE_LEN, sizeof(pinyin_save_req_t));
    if (!s_lock || !s_flash_lock || !s_fetch.lock || !s_draw_q || !s_save_q) {
        ESP_LOGE(TAG, "out of memory; pinyin toggle unavailable");
        return;
    }
    memset(s_slots, 0, sizeof(s_slots));

    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                      (esp_partition_subtype_t)PINYIN_PARTITION_SUBTYPE,
                                      PINYIN_PARTITION_LABEL);
    if (!s_part) {
        ESP_LOGE(TAG, "no pinyin partition; pinyin.* commands unavailable");
        return;
    }
    if (s_part->size < PINYIN_PARTITION_SIZE) {
        ESP_LOGE(TAG, "pinyin partition too small (%u bytes); pinyin.* commands unavailable",
                 (unsigned)s_part->size);
        return;
    }

    // Validate both slots. A slot counts only when its header checks
    // out and the stored bytes match their CRC, so a save interrupted
    // by a power cut reads as empty here.
    for (int slot = 0; slot < PINYIN_SLOT_COUNT; slot++) {
        uint8_t *image = NULL;
        size_t len = 0;
        if (pinyin_load_slot(slot, &image, &len) == NULL) {
            s_toggle.saved[slot] = true;
            s_slots[slot].len = (uint32_t)len;
            s_slots[slot].crc = pinyin_crc32(image, len);
            free(image);
        }
    }

    // Restore which slot is shown; fall back to the without-pinyin
    // image (the kids look at that first), then the with-pinyin one.
    int shown = -1;
    if (nvs_open(PINYIN_NVS_NAMESPACE, NVS_READWRITE, &s_nvs) == ESP_OK) {
        s_nvs_open = true;
        uint8_t v = 0;
        if (nvs_get_u8(s_nvs, PINYIN_NVS_SHOWN_KEY, &v) == ESP_OK &&
            v < PINYIN_SLOT_COUNT) {
            shown = v;
        }
    } else {
        ESP_LOGW(TAG, "could not open the pinyin NVS namespace; shown slot will not persist");
    }
    if (shown < 0 || !s_toggle.saved[shown]) {
        shown = s_toggle.saved[PINYIN_SLOT_WITHOUT]
                    ? PINYIN_SLOT_WITHOUT
                    : s_toggle.saved[PINYIN_SLOT_WITH] ? PINYIN_SLOT_WITH : -1;
    }
    s_toggle.shown = shown;

    // GPIO4/GPIO5: input, pull-up, falling edge (both buttons are
    // active-low). This runs after reterminal_buttons_init() (which
    // configures the same pins interrupt-disabled), so the interrupt
    // configuration here wins. When HOMEHUB_RETERMINAL_BUTTONS is off,
    // this is the only configuration the pins get.
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PINYIN_LEFT_GPIO) | (1ULL << PINYIN_RIGHT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    if (gpio_config(&cfg) != ESP_OK) {
        ESP_LOGE(TAG, "GPIO config failed; pinyin toggle unavailable");
        return;
    }
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "ISR service failed: %s; pinyin toggle unavailable",
                 esp_err_to_name(err));
        return;
    }
    if (gpio_isr_handler_add(PINYIN_LEFT_GPIO, pinyin_isr,
                             (void *)(intptr_t)PINYIN_LEFT_GPIO) != ESP_OK ||
        gpio_isr_handler_add(PINYIN_RIGHT_GPIO, pinyin_isr,
                             (void *)(intptr_t)PINYIN_RIGHT_GPIO) != ESP_OK) {
        ESP_LOGE(TAG, "ISR handler failed; pinyin toggle unavailable");
        return;
    }
    gpio_intr_enable(PINYIN_LEFT_GPIO);
    gpio_intr_enable(PINYIN_RIGHT_GPIO);
    // Wake from light sleep on a button press (active-low level).
    // This is what makes the toggle interrupt-only: the chip sleeps
    // until a press arrives, instead of a poll task waking it up.
    if (gpio_wakeup_enable(PINYIN_LEFT_GPIO, GPIO_INTR_LOW_LEVEL) != ESP_OK) {
        ESP_LOGW(TAG, "left button will not wake the chip from light sleep");
    }
    if (gpio_wakeup_enable(PINYIN_RIGHT_GPIO, GPIO_INTR_LOW_LEVEL) != ESP_OK) {
        ESP_LOGW(TAG, "right button will not wake the chip from light sleep");
    }
    if (esp_sleep_enable_gpio_wakeup() != ESP_OK) {
        ESP_LOGW(TAG, "GPIO wakeup could not be enabled; button presses while asleep may be missed");
    }

#if CONFIG_PM_ENABLE
    // v4.1: locks held for the whole draw (see pinyin_pm_acquire).
    // Without them a button wake can start the refresh while power
    // management is still cycling the chip in and out of light sleep,
    // and the panel holds BUSY low for the full 10 s timeout. Lock
    // creation failing is not fatal: draws run unlocked as v4 did.
    if (esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "pinyin_draw",
                           &s_draw_lock) != ESP_OK) {
        ESP_LOGW(TAG, "draw lock unavailable; button-path draws may time out");
        s_draw_lock = NULL;
    }
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "pinyin_draw_cpu",
                           &s_draw_freq_lock) != ESP_OK) {
        ESP_LOGW(TAG, "draw CPU lock unavailable");
        s_draw_freq_lock = NULL;
    }
#endif

    if (xTaskCreate(pinyin_draw_task, "pinyin_draw", PINYIN_TASK_STACK, NULL, 3,
                    NULL) != pdPASS ||
        xTaskCreate(pinyin_save_task, "pinyin_save", PINYIN_TASK_STACK, NULL, 2,
                    NULL) != pdPASS) {
        ESP_LOGE(TAG, "task creation failed; pinyin toggle unavailable");
        return;
    }
    s_available = true;
    ESP_LOGI(TAG, "pinyin toggle ready: without %s, with %s, showing %s",
             s_toggle.saved[PINYIN_SLOT_WITHOUT] ? "saved" : "empty",
             s_toggle.saved[PINYIN_SLOT_WITH] ? "saved" : "empty",
             shown >= 0 ? pinyin_slot_name(shown) : "none");
}
