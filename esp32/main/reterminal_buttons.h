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

// The reTerminal E1001/E1002 white buttons (Seeed ESPHome cookbook:
// three programmable buttons, GPIO3 green, GPIO4 right white,
// GPIO5 left white, all active-low). The stock Muse firmware only uses
// the green button (CONFIG_HOMEHUB_BUTTON_GPIO=3; the E1001 overlay
// says "The two white ones (GPIO4 and 5) are not used."). This module
// adds the two white ones, without touching the green button at all:
//
//   GPIO5 left white  -> "prev" (previous character)
//   GPIO4 right white -> "next" (next character)
//
// Each press is counted in RAM and also signalled to Muse's VM as a
// daemon request (POST /fs/write, see AGENTS.md "Requests to Muse's VM
// from your code"): the file workspace/e1001-buttons/button-press.json
// is overwritten with one JSON object per press. The file is only a
// trigger; the counts in buttons.read are authoritative, because a
// fast second press would overwrite the file before a watcher polls it.
//
//   {"direction":"prev","seq":7,"pressed_at_utc":"2026-11-16T20:57:03Z",
//    "pressed_at_uptime_ms":1234567}
//
// pressed_at_utc is null when the device clock has never been set
// (no NTP/RTC time yet); the watcher should use the file's write time
// as the wall-clock time in that case. seq is monotonic per boot and
// restarts at 1 after a reboot; counters are RAM-only for the same
// reason, so a reboot loses un-acked counts.

#pragma once

#include "cJSON.h"

// Configure GPIO4/GPIO5 as active-low inputs with pull-ups and start
// the poll and daemon-write tasks. Safe to call once at boot; logs and
// does nothing if the GPIOs cannot be configured. The green button
// (main/button.c) is untouched.
void reterminal_buttons_init(void);

// buttons.read: returns {"ok":true,"payload":{"left_count":N,
// "right_count":N,"last_direction":"prev"|"next"|null,
// "last_press_uptime_ms":N,"seq":N,"acked":true|false}}. The counts
// live under "payload", like every other command in the SDK: Muse's
// device.invoke wrapper only surfaces "payload", and v1's top-level
// counts came back as bare {"ok":true}. With no params, or
// {"ack":true}, the counts are cleared after the snapshot is taken,
// so a later read only reports presses since this one.
// {"ack":false} peeks without clearing.
// Returns NULL only on allocation failure.
cJSON *reterminal_buttons_command(cJSON *params);
