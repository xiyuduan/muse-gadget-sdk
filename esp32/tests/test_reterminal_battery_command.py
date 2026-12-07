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

"""reTerminal E1001/E1002 battery command (battery.read).

Host test: checks battery.read is advertised in link.register and
dispatched in on_ws_command() under the same Kconfig option, as
AGENTS.md "Adding a command" requires, and that the command is a thin
wrapper over the SDK's own reterminal_battery module (GPIO21 enable,
GPIO1 ADC, Seeed curve) rather than a second measurement path.

The voltage-to-percent conversion itself is already covered by the
SDK's own tests/test_reterminal_battery.py, which compiles the
production driver against fake ADC calls and checks every curve
endpoint, interpolation midpoints, monotonicity, clamping, and the
failure modes that leave device.health null. This test does not
duplicate that curve coverage; it checks the command wiring around it.
No board or IDF environment is needed.
"""

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ReterminalBatteryCommandTest(unittest.TestCase):
    def test_kconfig_option_defaults_on_for_reterminal_panels(self):
        kconfig = (ROOT / "main/Kconfig.projbuild").read_text()
        start = kconfig.index("config HOMEHUB_RETERMINAL_BATTERY")
        block = kconfig[start:kconfig.index("\n    config ", start + 1)]
        self.assertIn("HOMEHUB_LED_BACKEND_RETERMINAL_UC8179", block)
        self.assertIn("HOMEHUB_LED_BACKEND_RETERMINAL_SPECTRA6", block)
        self.assertIn("default y", block)

    def test_command_is_advertised_and_dispatched_with_the_feature(self):
        noise = (ROOT / "main/noise_control.cpp").read_text()
        start = noise.index("#if CONFIG_HOMEHUB_RETERMINAL_BATTERY")
        self.assertIn('add_command(commands, "battery.read"',
                      noise[start:noise.index("#endif", start)])
        app = (ROOT / "main/app.c").read_text()
        start = app.index("static cJSON *on_ws_command(")
        dispatch = app[start:app.index("unsupported command", start)]
        block = dispatch[dispatch.index("#if CONFIG_HOMEHUB_RETERMINAL_BATTERY"):]
        self.assertIn('"battery.read"', block[:block.index("#endif")])

    def test_command_is_a_thin_wrapper_over_the_sdk_module(self):
        app = (ROOT / "main/app.c").read_text()
        start = app.index("static cJSON *reterminal_battery_command(void)")
        fn = app[start:app.index("static cJSON *on_ws_command(", start)]
        self.assertIn("reterminal_battery_read(&mv, &pct)", fn)
        self.assertIn("reterminal_battery_available()", fn)
        self.assertIn('"battery_pct"', fn)
        self.assertIn('"battery_mv"', fn)
        # charging / USB power cannot be measured on this board: null.
        self.assertIn('cJSON_AddNullToObject(payload, "charging")', fn)
        self.assertIn('cJSON_AddNullToObject(payload, "usb_power")', fn)
        # Failure is a reasoned error, not silent nulls.
        self.assertIn('"unavailable"', fn)
        self.assertIn('"no_reading"', fn)
        # No second ADC reader in the command: no GPIO/ADC calls here.
        self.assertNotIn("GPIO_NUM_21", fn)
        self.assertNotIn("adc_oneshot", fn)

    def test_sdk_module_still_owns_the_measurement(self):
        src = (ROOT / "main/reterminal_battery.c").read_text()
        self.assertIn("GPIO_NUM_21", src)  # battery enable, active high
        self.assertIn("ADC_CHANNEL_0", src)  # GPIO1, ADC1 channel 0
        self.assertIn("ADC_ATTEN_DB_12", src)  # 12 dB attenuation
        self.assertIn("pin_mv * 2", src)  # 2:1 divider compensation
        self.assertIn("reterminal_battery_available", src)
        # device.health already surfaces the same reading.
        noise = (ROOT / "main/noise_control.cpp").read_text()
        self.assertIn("reterminal_battery_read(&rt_mv, &rt_pct)", noise)

    def test_conversion_is_covered_by_the_sdk_battery_test(self):
        test = (ROOT / "tests/test_reterminal_battery.py").read_text()
        # Curve endpoints, an interpolation midpoint, and the sweep
        # that proves monotonicity and clamping.
        self.assertIn("{4150,100}", test)
        self.assertIn("{3270,0}", test)
        self.assertIn("pin_mv=1888", test)
        self.assertIn("pct==55", test)


if __name__ == "__main__":
    unittest.main()
