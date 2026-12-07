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
// dedicated flash partition ("pinyin", 256 KB): slot 0 without pinyin,
// slot 1 with pinyin. The kids look at the no-pinyin image first; a
// white-button press (either button, GPIO4 or GPIO5) shows the pinyin
// image, the next press hides it again. Only the current character's
// pair is stored (~100 KB); all 1,000 characters stay in the app /
// Google Drive, and Muse sends a new pair when the character changes,
// so no SD card is needed.
//
// The toggle is interrupt-only: the buttons are GPIO interrupt wake
// sources from light sleep (esp_sleep_enable_gpio_wakeup), with a
// 50 ms edge-ignore debounce in the draw task. There is no polling
// task anywhere in this module, so the v3 battery fix (modem sleep +
// light sleep, ~0.34%/hour) is preserved: a press costs one wake, one
// flash read and one e-paper refresh, then the chip sleeps again.
// The green button (GPIO3, pairing/wake/reset) is untouched.

#pragma once

#include "cJSON.h"
#include "noise_control.h"

// Configure GPIO4/GPIO5 as interrupt wake sources, validate the two
// stored slots, restore which one is shown, and start the draw and
// save tasks. Safe to call once at boot, after led_status_init();
// logs and disables the feature (commands answer "unavailable") if
// the pinyin partition is missing. Never aborts boot.
void reterminal_pinyin_init(void);

// Dispatches pinyin.save / pinyin.status / pinyin.show / pinyin.toggle.
// pinyin.save, pinyin.show and pinyin.toggle are async: they return
// {"_async":true} at once and deliver their result later with
// noise_ctrl_send_command_result(), the same shape as
// display.draw_file. pinyin.status answers synchronously.
// Returns NULL only on allocation failure.
cJSON *reterminal_pinyin_command(const char *command, cJSON *params,
                                 const char *request_id,
                                 noise_ctrl_session_generation_t session_generation);
