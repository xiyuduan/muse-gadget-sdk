# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""reTerminal E1001/E1002 battery fix (v3): modem sleep + light sleep.

Host test: static checks over the sources, in the style of
tests/test_reterminal_buttons.py. No board or IDF environment needed.

What it pins down:
  - the two power options exist, default on, scoped to the reTerminal
    boards, and the button poll option exists, default off;
  - the board profiles enable the ESP-IDF power-management pieces
    light sleep needs (and do NOT enable CPU power-down, which this
    Link-only board cannot use);
  - reterminal_power.c asks the radio for MAX_MODEM and the CPU for
    automatic light sleep, re-applies modem sleep on every reconnect,
    and never aborts boot when power management is unavailable;
  - the white-button poll task is compiled out by default while
    buttons.read keeps answering (with zero counts);
  - the init is wired into app.c and CMakeLists.txt under the same
    "either option on" condition.
"""

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


def kconfig_block(kconfig, name):
    start = kconfig.index(f"config {name}")
    end = kconfig.index("\n    config ", start + 1)
    return kconfig[start:end]


class ReterminalPowerTest(unittest.TestCase):
    def test_power_options_exist_with_defaults(self):
        kconfig = (ROOT / "main/Kconfig.projbuild").read_text()
        backends = ("depends on HOMEHUB_LED_BACKEND_RETERMINAL_UC8179 "
                    "|| HOMEHUB_LED_BACKEND_RETERMINAL_SPECTRA6")
        for name in ("HOMEHUB_RETERMINAL_MODEM_SLEEP",
                     "HOMEHUB_RETERMINAL_LIGHT_SLEEP"):
            block = kconfig_block(kconfig, name)
            self.assertIn(backends, block)
            self.assertIn("default y", block)
        poll = kconfig_block(kconfig, "HOMEHUB_RETERMINAL_BUTTONS_POLL")
        self.assertIn("depends on HOMEHUB_RETERMINAL_BUTTONS", poll)
        self.assertIn("default n", poll)

    def test_board_profiles_enable_power_management(self):
        # Light sleep needs CONFIG_PM_ENABLE and tickless idle;
        # esp_pm_configure() refuses it otherwise. The E1001 also
        # gains the MIN_MODEM baseline the E1002 profile already had
        # (enabled there after battery runtime testing).
        for board in ("reterminal-e1001", "reterminal-e1002"):
            sdkconfig = (ROOT / f"devices/sdkconfig.{board}").read_text()
            self.assertIn("CONFIG_PM_ENABLE=y", sdkconfig)
            self.assertIn("CONFIG_FREERTOS_USE_TICKLESS_IDLE=y", sdkconfig)
            self.assertIn("CONFIG_HOMEHUB_WIFI_MIN_MODEM=y", sdkconfig)
            # Not a power-test image: the board keeps its production
            # firmware, it is not rebuilt as the measurement harness.
            self.assertNotIn("CONFIG_MUSE_POWER_TEST=y", sdkconfig)

    def test_no_cpu_power_down(self):
        # CPU power-down in light sleep needs retention memory plus a
        # power lock held at boot and released by the UI input layer
        # (muse_input_power_init / set_cpu_low). Neither exists on a
        # Link-only board, so enabling it would leave the CPU state
        # unretained across light sleep. The module must not ask for
        # it, and the profiles must not turn it on.
        src = (ROOT / "main/reterminal_power.c").read_text()
        self.assertNotIn("esp_sleep_cpu_retention_init", src)
        self.assertNotIn("PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP", src)
        for board in ("reterminal-e1001", "reterminal-e1002"):
            sdkconfig = (ROOT / f"devices/sdkconfig.{board}").read_text()
            self.assertNotIn("CONFIG_PM_POWER_DOWN_CPU_IN_LIGHT_SLEEP=y",
                             sdkconfig)

    def test_modem_sleep_wiring(self):
        src = (ROOT / "main/reterminal_power.c").read_text()
        # The option guards two blocks (the apply/handler helpers, and
        # the init half that calls them); check their union.
        blocks = []
        pos = 0
        while True:
            try:
                start = src.index("#if CONFIG_HOMEHUB_RETERMINAL_MODEM_SLEEP", pos)
            except ValueError:
                break
            end = src.index("#endif", start)
            blocks.append(src[start:end])
            pos = end
        self.assertEqual(len(blocks), 2)
        joined = "\n".join(blocks)
        # MAX_MODEM: wake every listen interval (~1 s), not every DTIM.
        self.assertIn("esp_wifi_set_ps(WIFI_PS_MAX_MODEM)", joined)
        # Re-applied on every (re)connect, so a reassociation can never
        # silently drop back to always-on RX.
        self.assertIn("IP_EVENT_STA_GOT_IP", joined)
        self.assertIn("esp_event_handler_instance_register", joined)
        # The session loop's idle select waits 100 ms, not 10 ms, once
        # quiet (noise_control.cpp idle_wait).
        self.assertIn("noise_ctrl_set_power_save(true)", joined)

    def test_light_sleep_wiring(self):
        src = (ROOT / "main/reterminal_power.c").read_text()
        start = src.index("#if CONFIG_HOMEHUB_RETERMINAL_LIGHT_SLEEP")
        block = src[start:src.index("#endif", start)]
        # Same shape as muse_input.c set_cpu_low(): 240 MHz max, the
        # 40 MHz crystal min, automatic light sleep on.
        self.assertIn("esp_pm_configure(&pm)", block)
        self.assertIn(".max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ", block)
        self.assertIn(".min_freq_mhz = CONFIG_XTAL_FREQ", block)
        self.assertIn(".light_sleep_enable = true", block)
        # The applied config is read back and logged, so the monitor
        # shows whether light sleep really took.
        self.assertIn("esp_pm_get_configuration(&actual)", block)
        # A power feature must never abort boot: a missing
        # CONFIG_PM_ENABLE / tickless idle is logged, not fatal.
        self.assertNotIn("ESP_ERROR_CHECK", src)

    def test_init_is_wired_in_app_and_cmake(self):
        app_cond = ("CONFIG_HOMEHUB_RETERMINAL_MODEM_SLEEP || "
                    "CONFIG_HOMEHUB_RETERMINAL_LIGHT_SLEEP")
        app = (ROOT / "main/app.c").read_text()
        self.assertIn(f"#if {app_cond}", app)
        self.assertIn('#include "reterminal_power.h"', app)
        self.assertIn("reterminal_power_init();", app)
        cmake = (ROOT / "main/CMakeLists.txt").read_text()
        self.assertIn("if(CONFIG_HOMEHUB_RETERMINAL_MODEM_SLEEP OR "
                      "CONFIG_HOMEHUB_RETERMINAL_LIGHT_SLEEP)", cmake)
        self.assertIn('list(APPEND GADGET_SRCS "reterminal_power.c")', cmake)
        # esp_pm.h needs the component in main/'s requirements.
        self.assertIn("esp_pm", cmake)

    def test_button_poll_is_gated_off_by_default(self):
        src = (ROOT / "main/reterminal_buttons.c").read_text()
        # The 20 ms poll task is created only when the poll option is
        # on. A task waking 50 times a second caps light sleep at
        # 20 ms bursts.
        gated = src[src.index("#if CONFIG_HOMEHUB_RETERMINAL_BUTTONS_POLL"):]
        self.assertIn('xTaskCreate(poll_task, "btn_lr", 4096, NULL, 2, NULL);',
                      gated[:gated.index("#endif")])
        # The sender task still runs: it blocks on the press queue, so
        # it costs no wakeups, and re-enabling the poll option restores
        # the full path without other changes.
        self.assertIn('xTaskCreate(sender_task, "btn_send", 4096, NULL, 2, NULL);',
                      src)
        # buttons.read keeps answering, with zero counts while polling
        # is off: the handler is untouched.
        fn = src[src.index("cJSON *reterminal_buttons_command(cJSON *params)"):]
        self.assertIn('cJSON_AddNumberToObject(payload, "left_count", s_left_count)',
                      fn)
        self.assertIn('cJSON_AddNumberToObject(payload, "right_count", s_right_count)',
                      fn)

    def test_power_module_leaves_buttons_and_pairing_alone(self):
        src = (ROOT / "main/reterminal_power.c").read_text()
        # No green-button (GPIO3) or pairing code in the power module.
        self.assertNotIn("GPIO_NUM_3", src)
        self.assertNotIn("button_init", src)
        self.assertNotIn("GADGET_SDK_TOKEN", src)


if __name__ == "__main__":
    unittest.main()
