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

#pragma once

// Power saving for the reTerminal E1001/E1002 (Link-only boards).
//
// v3 battery fix: the stock firmware holds the Wi-Fi radio in RX and
// the CPU at full speed around the clock (about 100 mA, so the
// 2000 mAh cell lasts under a day unplugged), because nothing on a
// Link-only board ever asks the radio or the CPU to sleep: the
// muse_link power-state machine (muse_wifi_power) is only driven by
// the voice/video boards, and wifi_mgr starts the E1001 with
// WIFI_PS_NONE. This module does what those boards never do:
//
//   - modem sleep (HOMEHUB_RETERMINAL_MODEM_SLEEP): WIFI_PS_MAX_MODEM,
//     so the radio sleeps between beacons and wakes about every
//     second (the listen interval wifi_mgr joins with). Applied once
//     Wi-Fi is up and re-applied on every reconnect. Also tells the
//     Link session to poll less often while idle
//     (noise_ctrl_set_power_save), so its select waits stretch from
//     10 ms to 100 ms when quiet.
//   - automatic light sleep (HOMEHUB_RETERMINAL_LIGHT_SLEEP):
//     esp_pm_configure() with the CPU at 240 MHz max / 40 MHz min and
//     light sleep on, so the CPU halts whenever nothing holds a power
//     management lock. RAM is retained and Wi-Fi stays associated, so
//     the device still answers device.invoke, battery.read and draws,
//     up to about a second late in MAX_MODEM.
//
// Deliberately NOT done here: powering the CPU down in light sleep
// (CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP). That needs retention
// memory plus a power lock held at boot and released by the UI input
// layer (muse_input_power_init / set_cpu_low), neither of which exists
// on a Link-only board; enabling it without that init would leave the
// CPU state unretained across light sleep. The CPU therefore stays
// powered (clock-gated) in light sleep, which costs on the order of
// a milliamp against the deep power-down variant and keeps the change
// safe.
//
// The two options are independent: either can be turned off in
// menuconfig. With modem sleep off the board keeps the MIN_MODEM
// baseline the E1002 profile sets in its sdkconfig; with light sleep
// off there is no CPU halt at all. Neither option touches pairing,
// the token flow, display.draw_file, battery.read or device.health.
void reterminal_power_init(void);
