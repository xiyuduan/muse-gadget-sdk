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

#include "reterminal_power.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_pm.h"
#include "esp_wifi.h"
#include "noise_control.h"

static const char *TAG = "link.power";

// Why this module exists (see the header): on a Link-only board no
// code ever calls muse_wifi_power() — its only callers are the voice
// boards (muse_voice.c) and the video boards (muse_video_wifi.c) —
// and wifi_mgr starts the E1001 with WIFI_PS_NONE (the E1002 profile
// is the only reTerminal one that sets HOMEHUB_WIFI_MIN_MODEM). So
// the radio sits in RX and the CPU at 240 MHz forever, about 100 mA,
// and the 2000 mAh cell is empty in under a day. The e-paper panel
// itself is innocent: it draws power only while an image changes.
//
// What still wakes the chip once this is on (audit of the E1001
// build, steady state, paired, idle):
//   - Wi-Fi beacons: in MAX_MODEM the station wakes every listen
//     interval (wifi_mgr joins with 10, about 1 s). This is the
//     floor light sleep works around, not a defect.
//   - Green button task (main/button.c): polls GPIO3 every 50 ms.
//     Kept as-is — it is the pairing-confirm / 5 s-hold reset path —
//     and its cost is a few microseconds of CPU 20 times a second.
//   - Link session loop (main/noise_control.cpp idle_wait): blocks in
//     lwip_select for at most 10 ms while idle, 100 ms once
//     noise_ctrl_set_power_save(true) below has quieted it for over a
//     second. Inbound traffic wakes the select at once, so the longer
//     wait costs no latency on incoming invokes or draws.
//   - Heartbeat task (main/app.c): a tick at most every 5 s
//     (semaphore timeout), brief logging and state work.
//   - SHT4x sensor task (main/reterminal_sht4x.c): one ~10 ms I2C
//     measurement every 10 s. Negligible.
//   - Tunnel keepalive (noise_control.cpp): one ping every 60 s while
//     idle. Negligible.
//   - VM auth refresh (main/app.c): at most every 30 min while the
//     session is up. Negligible.
//   - E-paper status task (main/epaper_status.c): notification-driven
//     only; it redraws when the state changes, never periodically.
//   - BLE: fully shut down after pairing (ble_server_full_shutdown
//     in app.c); nothing advertises while paired.
//   - Battery divider (GPIO21): the SDK battery module leaves it
//     enabled after init; its draw is a fixed small offset (tens of
//     microamps for a divider of this kind) and is already inside the
//     board-level estimate's margin.
// No periodic esp_timer exists in main/, and no app code in the E1001
// build holds an ESP_PM_NO_LIGHT_SLEEP lock: muse_input.c and
// muse_console.c (the two in-tree holders) are only compiled for
// boards with the full Muse UI (CONFIG_MUSE_ENABLED; main.c guards
// muse_glue_start() the same way), and the E1001 is Link-only. The
// only locks left are the Wi-Fi driver's own, which it releases
// between beacons — that is what makes light sleep possible here.
// If light sleep ever fails to engage on hardware, the first suspects
// are a new periodic task or a new lock; the monitor log lines below
// say which half of this module applied.

#if CONFIG_HOMEHUB_RETERMINAL_MODEM_SLEEP
// Put the radio in MAX_MODEM. Safe to call once Wi-Fi is started,
// before or after the station associates: the setting applies at
// association time and the driver keeps it across reconnects. The
// GOT_IP handler below re-applies it anyway, so a reassociation can
// never silently drop back to always-on RX.
static void apply_modem_sleep(void) {
    esp_err_t err = esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Wi-Fi MAX_MODEM: radio sleeps between beacons, wakes about every 1 s (listen interval 10)");
    } else {
        ESP_LOGW(TAG, "esp_wifi_set_ps(MAX_MODEM) failed: %s", esp_err_to_name(err));
    }
}

static void on_got_ip(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg;
    (void)base;
    (void)id;
    (void)data;
    apply_modem_sleep();
}
#endif

void reterminal_power_init(void) {
#if CONFIG_HOMEHUB_RETERMINAL_LIGHT_SLEEP
    // Same shape as muse_input.c set_cpu_low(): 240 MHz when busy,
    // the 40 MHz crystal when idle, and automatic light sleep whenever
    // no power-management lock is held. esp_pm_configure() returns
    // ESP_ERR_NOT_SUPPORTED when CONFIG_PM_ENABLE or tickless idle is
    // off; that is a configuration problem, not a boot failure, so log
    // it and carry on without light sleep.
    esp_pm_config_t pm = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CONFIG_XTAL_FREQ,
        .light_sleep_enable = true,
    };
    esp_err_t err = esp_pm_configure(&pm);
    if (err == ESP_OK) {
        esp_pm_config_t actual;
        if (esp_pm_get_configuration(&actual) == ESP_OK) {
            ESP_LOGI(TAG,
                     "automatic light sleep on: CPU %d MHz max / %d MHz min, light_sleep=%s",
                     (int)actual.max_freq_mhz, (int)actual.min_freq_mhz,
                     actual.light_sleep_enable ? "on" : "OFF?!");
        } else {
            ESP_LOGI(TAG, "automatic light sleep on (config readback unavailable)");
        }
    } else {
        ESP_LOGW(TAG, "esp_pm_configure failed: %s (light sleep off; check CONFIG_PM_ENABLE + CONFIG_FREERTOS_USE_TICKLESS_IDLE)",
                 esp_err_to_name(err));
    }
#endif
#if CONFIG_HOMEHUB_RETERMINAL_MODEM_SLEEP
    // The session loop's idle select waits 100 ms instead of 10 ms
    // once quiet for over a second (noise_control.cpp idle_wait), so
    // light sleep gets longer uninterrupted bursts. Inbound traffic
    // still wakes the select immediately.
    noise_ctrl_set_power_save(true);
    // wifi_mgr_init() already ran in app_run() before this init, so
    // the radio is started and this applies before the first connect.
    // The GOT_IP handler covers every later (re)connect.
    apply_modem_sleep();
    // Note: no second `err` here — the light-sleep block above already
    // declares one in this scope when both options are on.
    esp_err_t reg_err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                            on_got_ip, NULL, NULL);
    if (reg_err != ESP_OK) {
        ESP_LOGW(TAG, "could not register connect handler: %s (MAX_MODEM still applies from boot; a reconnect may need a reboot to re-apply)",
                 esp_err_to_name(reg_err));
    }
#endif
}
