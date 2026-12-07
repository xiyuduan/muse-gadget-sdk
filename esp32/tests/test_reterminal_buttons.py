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

"""reTerminal E1001/E1002 white buttons (GPIO4/GPIO5 -> buttons.read).

Host test: compiles the pure debounce logic in
main/reterminal_buttons_logic.h and runs press sequences through it
(bounce must not double-fire, a long hold fires once, two presses fire
twice, a sub-50 ms flick fires never), and checks the command is
advertised in link.register and dispatched in on_ws_command() under
the same Kconfig option, as AGENTS.md "Adding a command" requires.
No board or IDF environment is needed.
"""

from pathlib import Path
import os
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ReterminalButtonsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        out = Path(cls.temp.name)
        cc = shlex.split(os.environ.get("CC", "cc"))
        cmd = [*cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-I", str(ROOT / "main"),
               str(ROOT / "tests/reterminal_buttons_harness.c"),
               "-o", str(out / "buttons")]
        compiled = subprocess.run(cmd, capture_output=True, text=True)
        if compiled.returncode:
            raise AssertionError(compiled.stdout + compiled.stderr)
        cls.out = out

    def test_debounce_logic(self):
        result = subprocess.run([str(self.out / "buttons")],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(result.stdout.strip(), "ok")

    def test_command_is_advertised_and_dispatched_with_the_feature(self):
        kconfig = (ROOT / "main/Kconfig.projbuild").read_text()
        self.assertIn("config HOMEHUB_RETERMINAL_BUTTONS", kconfig)
        noise = (ROOT / "main/noise_control.cpp").read_text()
        start = noise.index("#if CONFIG_HOMEHUB_RETERMINAL_BUTTONS")
        self.assertIn('add_command(commands, "buttons.read"',
                      noise[start:noise.index("#endif", start)])
        app = (ROOT / "main/app.c").read_text()
        start = app.index("static cJSON *on_ws_command(")
        dispatch = app[start:app.index("unsupported command", start)]
        block = dispatch[dispatch.index("#if CONFIG_HOMEHUB_RETERMINAL_BUTTONS"):]
        self.assertIn('"buttons.read"', block[:block.index("#endif")])

    def test_white_buttons_use_gpio4_gpio5_and_daemon_write(self):
        src = (ROOT / "main/reterminal_buttons.c").read_text()
        self.assertIn("GPIO_NUM_5", src)  # left white -> prev
        self.assertIn("GPIO_NUM_4", src)  # right white -> next
        self.assertIn('"POST", "/fs/write"', src)
        self.assertIn("workspace/e1001-buttons/button-press.json", src)
        # The green button's module and GPIO are untouched by this file.
        self.assertNotIn("GPIO_NUM_3", src)
        self.assertNotIn("button_init", src)

    def test_buttons_read_nests_counts_under_payload(self):
        # v2: Muse's device.invoke wrapper only surfaces "payload"
        # (battery.read and sensors.read both nest under it). v1 put
        # the counts at the top level, so buttons.read came back as
        # bare {"ok":true} with the counts dropped.
        src = (ROOT / "main/reterminal_buttons.c").read_text()
        start = src.index("cJSON *reterminal_buttons_command(cJSON *params)")
        fn = src[start:]
        self.assertIn('cJSON_AddItemToObject(result, "payload", payload)', fn)
        for field in ("left_count", "right_count", "last_direction",
                      "last_press_uptime_ms", "seq", "acked"):
            self.assertIn(f'"{field}"', fn)
            # No top-level copy of any count field.
            self.assertNotIn(f'cJSON_AddNumberToObject(result, "{field}"',
                             fn)
            self.assertNotIn(f'cJSON_AddStringToObject(result, "{field}"',
                             fn)
            self.assertNotIn(f'cJSON_AddBoolToObject(result, "{field}"',
                             fn)
        # Ack semantics unchanged: acked reads clear the counts, a peek
        # with ack:false does not.
        self.assertIn("s_left_count = 0;", fn)
        self.assertIn("s_right_count = 0;", fn)

    def test_daemon_callback_keeps_the_head_status(self):
        # v2: a daemon reply arrives as a response head (real HTTP
        # status, end=false) followed by body chunks with status 0 and
        # end=true on the last one (noise_control.h, req_on_frame()).
        # Judging the reply by the final frame's status logs "write
        # failed, status 0" for every reply, success or refusal alike,
        # which is exactly what v1 did on hardware. Both in-tree
        # callers keep the head status across 0-status chunks
        # (image_fetch.c vm_on_frame, muse_apps_vm.c on_frame:
        # "if (status) status = status").
        src = (ROOT / "main/reterminal_buttons.c").read_text()
        start = src.index("static void on_daemon_frame(")
        fn = src[start:src.index("static void sender_task(", start)]
        self.assertIn("if (status) st->head_status = status;", fn)
        self.assertIn("head == 200", fn)
        # A refusal is logged with the daemon's HTTP status and the
        # start of its body, not just the chunk's status 0.
        self.assertIn("write refused: HTTP %d", fn)
        # A dropped stream (-1 / -2) is reported as dropped, not as a
        # write failure with a made-up HTTP status.
        self.assertIn("link dropped (status %d)", fn)
        # The old v1 verdict must be gone.
        self.assertNotIn("write failed, status %d", fn)

    def test_daemon_write_carries_the_gadget_headers(self):
        # v2: POST /fs/write carries the same headers as the working
        # in-tree caller (muse_apps_vm.c post_json via gadget_headers())
        # and Muse's own chat requests (muse_chat_link.c request()):
        # x-request-id, x-app-id "hatch-web", Accept and Content-Type.
        # v1 sent only a bare content-type; the repo's
        # test_every_request_carries_the_gadgets_headers enforces the
        # full set for every muse_apps_vm request.
        src = (ROOT / "main/reterminal_buttons.c").read_text()
        start = src.index("static void sender_task(void *arg)")
        fn = src[start:src.index("static void record_press(", start)]
        self.assertIn('"x-request-id"', fn)
        self.assertIn('"x-app-id", "hatch-web"', fn)
        self.assertIn('"Accept", "application/json"', fn)
        self.assertIn('"Content-Type", "application/json"', fn)
        self.assertIn("esp_random()", fn)
        # Same 5 s send wait as muse_apps_vm.c's post_json.
        self.assertIn("SEND_WAIT_MS", fn)
        self.assertIn("#define SEND_WAIT_MS 5000", src)


if __name__ == "__main__":
    unittest.main()
