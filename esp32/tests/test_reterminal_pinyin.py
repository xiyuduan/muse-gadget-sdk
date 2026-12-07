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

"""reTerminal E1001/E1002 two-image pinyin toggle (v4).

Host test: compiles the pure CRC/header/toggle logic in
main/reterminal_pinyin_logic.h and runs it through a harness (CRC-32
test vector, header pack/parse with every bad field rejected, slot
layout, toggle debounce/flip/unsaved-target cases), and checks the
wiring: the four pinyin.* commands are advertised in link.register
and dispatched in on_ws_command() under the same Kconfig option, the
pinyin partition is appended past every existing partition in the
reTerminal table without moving one, the toggle is interrupt-only
(no poll task), and the v3 battery settings are untouched. No board
or IDF environment is needed.
"""

from pathlib import Path
import os
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
COMMANDS = ("pinyin.save", "pinyin.status", "pinyin.show", "pinyin.toggle")

# Minimal stub IDF headers for compiling the production module on host.
# The real image_fetch.h, led_status.h and noise_control.h are light
# enough to use as-is (they only need sdkconfig.h and a cJSON
# declaration); the rest of the IDF surface the module touches is
# stubbed here. The stub cJSON declares only the functions the module
# calls; the real cJSON.h is absent without a prior idf.py build.
PINYIN_FAKES = {
    "sdkconfig.h": "#pragma once\n",
    "esp_attr.h": "#pragma once\n#define IRAM_ATTR\n",
    "esp_err.h": """#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define ESP_ERR_INVALID_STATE 0x103
const char *esp_err_to_name(esp_err_t code);
""",
    "esp_heap_caps.h": """#pragma once
#include <stddef.h>
#include <stdint.h>
#define MALLOC_CAP_SPIRAM (1 << 3)
void *heap_caps_malloc(size_t size, uint32_t caps);
void *heap_caps_realloc(void *ptr, size_t size, uint32_t caps);
""",
    "esp_log.h": """#pragma once
#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#define ESP_LOGE(tag, ...) ((void)(tag))
""",
    "esp_partition.h": """#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
typedef enum { ESP_PARTITION_TYPE_APP = 0x00, ESP_PARTITION_TYPE_DATA = 0x01,
               ESP_PARTITION_TYPE_ANY = 0xff } esp_partition_type_t;
typedef uint8_t esp_partition_subtype_t;
typedef struct { esp_partition_type_t type; esp_partition_subtype_t subtype;
                 uint32_t address; uint32_t size; char label[17];
                 bool encrypted; } esp_partition_t;
const esp_partition_t *esp_partition_find_first(esp_partition_type_t type,
                                                esp_partition_subtype_t subtype,
                                                const char *label);
esp_err_t esp_partition_read(const esp_partition_t *partition, size_t src_offset,
                             void *dst, size_t size);
esp_err_t esp_partition_write(const esp_partition_t *partition, size_t dst_offset,
                              const void *src, size_t size);
esp_err_t esp_partition_erase_range(const esp_partition_t *partition, size_t offset,
                                    size_t size);
""",
    "esp_sleep.h": """#pragma once
#include "esp_err.h"
esp_err_t esp_sleep_enable_gpio_wakeup(void);
""",
    "esp_pm.h": """#pragma once
#include "esp_err.h"
typedef enum { ESP_PM_CPU_FREQ_MAX, ESP_PM_APB_FREQ_MAX,
               ESP_PM_NO_LIGHT_SLEEP } esp_pm_lock_type_t;
typedef void *esp_pm_lock_handle_t;
esp_err_t esp_pm_lock_create(esp_pm_lock_type_t lock_type, int arg,
                             const char *name, esp_pm_lock_handle_t *out_handle);
esp_err_t esp_pm_lock_acquire(esp_pm_lock_handle_t handle);
esp_err_t esp_pm_lock_release(esp_pm_lock_handle_t handle);
esp_err_t esp_pm_lock_delete(esp_pm_lock_handle_t handle);
""",
    "esp_timer.h": """#pragma once
#include <stdint.h>
int64_t esp_timer_get_time(void);
""",
    "nvs.h": """#pragma once
#include <stdint.h>
#include "esp_err.h"
typedef uint32_t nvs_handle_t;
typedef enum { NVS_READONLY, NVS_READWRITE } nvs_open_mode_t;
#define ESP_ERR_NVS_NOT_FOUND 0x1102
esp_err_t nvs_open(const char *namespace_name, nvs_open_mode_t open_mode,
                   nvs_handle_t *out_handle);
esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out_value);
esp_err_t nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value);
esp_err_t nvs_commit(nvs_handle_t handle);
""",
    "cJSON.h": """#pragma once
#include <stdbool.h>
#include <stddef.h>
typedef struct cJSON { struct cJSON *next, *prev, *child; int type;
                       char *valuestring; int valueint; double valuedouble;
                       char *string; } cJSON;
cJSON *cJSON_CreateObject(void);
cJSON *cJSON_AddObjectToObject(cJSON *object, const char *name);
cJSON *cJSON_AddBoolToObject(cJSON *object, const char *name, bool boolean);
cJSON *cJSON_AddStringToObject(cJSON *object, const char *name, const char *string);
cJSON *cJSON_AddNumberToObject(cJSON *object, const char *name, double number);
cJSON *cJSON_AddNullToObject(cJSON *object, const char *name);
bool cJSON_AddItemToObject(cJSON *object, const char *name, cJSON *item);
cJSON *cJSON_GetObjectItem(const cJSON *object, const char *string);
void cJSON_Delete(cJSON *item);
static inline bool cJSON_IsString(const cJSON *item) {
    return item != NULL && item->type == 256;
}
""",
    "driver/gpio.h": """#pragma once
#include <stdint.h>
#include "esp_err.h"
typedef int gpio_num_t;
#define GPIO_NUM_4 4
#define GPIO_NUM_5 5
typedef enum { GPIO_INTR_DISABLE = 0, GPIO_INTR_POSEDGE, GPIO_INTR_NEGEDGE,
               GPIO_INTR_ANYEDGE, GPIO_INTR_LOW_LEVEL, GPIO_INTR_HIGH_LEVEL,
               GPIO_INTR_MAX } gpio_int_type_t;
typedef enum { GPIO_MODE_DISABLE = 0, GPIO_MODE_INPUT, GPIO_MODE_OUTPUT,
               GPIO_MODE_INPUT_OUTPUT } gpio_mode_t;
typedef enum { GPIO_PULLUP_DISABLE = 0, GPIO_PULLUP_ENABLE } gpio_pullup_t;
typedef enum { GPIO_PULLDOWN_DISABLE = 0, GPIO_PULLDOWN_ENABLE } gpio_pulldown_t;
typedef struct { uint64_t pin_bit_mask; gpio_mode_t mode;
                 gpio_pullup_t pull_up_en; gpio_pulldown_t pull_down_en;
                 gpio_int_type_t intr_type; } gpio_config_t;
typedef void (*gpio_isr_t)(void *);
esp_err_t gpio_config(const gpio_config_t *config);
esp_err_t gpio_install_isr_service(int intr_alloc_flags);
esp_err_t gpio_isr_handler_add(gpio_num_t gpio_num, gpio_isr_t isr_handler,
                               void *args);
esp_err_t gpio_intr_enable(gpio_num_t gpio_num);
esp_err_t gpio_wakeup_enable(gpio_num_t gpio_num, gpio_int_type_t intr_type);
""",
    "driver/jpeg_decode.h": "#pragma once\n",
    "freertos/FreeRTOS.h": """#pragma once
#include <stdint.h>
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portYIELD_FROM_ISR(x) ((void)(x))
""",
    "freertos/queue.h": """#pragma once
#include "freertos/FreeRTOS.h"
typedef void *QueueHandle_t;
QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t ticks);
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t ticks);
BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *item,
                             BaseType_t *higher);
""",
    "freertos/semphr.h": """#pragma once
#include "freertos/FreeRTOS.h"
typedef void *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore);
""",
    "freertos/task.h": """#pragma once
#include "freertos/FreeRTOS.h"
typedef void (*TaskFunction_t)(void *);
typedef void *TaskHandle_t;
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack_depth,
                       void *params, UBaseType_t priority, TaskHandle_t *handle);
void vTaskDelay(TickType_t ticks);
""",
    "rom/tjpgd.h": """#pragma once
#include <stdint.h>
typedef uint8_t BYTE;
typedef unsigned int UINT;
typedef uint16_t WORD;
typedef struct { WORD left, top, right, bottom; } JRECT;
typedef enum { JDR_OK = 0, JDR_INTR, JDR_INP, JDR_MEM1, JDR_MEM2, JDR_PAR,
               JDR_BUSY, JDR_FMT1, JDR_FMT2, JDR_FMT3 } JRESULT;
typedef struct JDEC { void *device; WORD width, height; } JDEC;
JRESULT jd_prepare(JDEC *jd, UINT (*infunc)(JDEC *, BYTE *, UINT), void *work,
                   UINT sz_work, void *dev);
JRESULT jd_decomp(JDEC *jd, UINT (*outfunc)(JDEC *, void *, JRECT *), UINT scale);
""",
}


def parse_partitions(text):
    """Parse a partitions.csv into {name: (type, subtype, offset, size)}."""
    def size(value):
        value = value.strip()
        if value.endswith(("M", "m")):
            return int(value[:-1], 0) * 1024 * 1024
        if value.endswith(("K", "k")):
            return int(value[:-1], 0) * 1024
        return int(value, 0)

    rows = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        name, ptype, subtype, offset, size_str, *_ = [f.strip() for f in line.split(",")]
        rows[name] = (ptype, subtype, int(offset, 0), size(size_str))
    return rows


class ReterminalPinyinTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        out = Path(cls.temp.name)
        cc = shlex.split(os.environ.get("CC", "cc"))
        cmd = [*cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
               "-I", str(ROOT / "main"),
               str(ROOT / "tests/reterminal_pinyin_harness.c"),
               "-o", str(out / "pinyin")]
        compiled = subprocess.run(cmd, capture_output=True, text=True)
        if compiled.returncode:
            raise AssertionError(compiled.stdout + compiled.stderr)
        cls.out = out

    def test_logic_harness(self):
        result = subprocess.run([str(self.out / "pinyin")],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(result.stdout.strip(), "ok")

    def test_module_compiles_against_stub_idf_headers(self):
        # No ESP-IDF in this VM, so the production module is compiled
        # to an object against stub IDF headers, as v3 did for
        # reterminal_power.c. Both JPEG branches: the ESP32-S3 ROM
        # TJpgDec path and the P4 peripheral path (which reports
        # unsupported). A real firmware build on the Mac is still the
        # only full check; this catches typos, type errors and missing
        # declarations in the new module before the patch is cut.
        fakes = Path(self.temp.name) / "pinyin_fakes"
        for rel, text in PINYIN_FAKES.items():
            path = fakes / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        cc = shlex.split(os.environ.get("CC", "cc"))
        flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-D_GNU_SOURCE",
                 # PM enabled so the v4.1 draw locks (guarded by
                 # CONFIG_PM_ENABLE) are compiled too.
                 "-DCONFIG_PM_ENABLE=1",
                 "-I", str(fakes), "-I", str(ROOT / "main")]
        for name, defs in (
                ("s3-tjpgd", ["-DCONFIG_SOC_JPEG_DECODE_SUPPORTED=0",
                              "-DCONFIG_ESP_ROM_HAS_JPEG_DECODE=1"]),
                ("p4-peripheral", ["-DCONFIG_SOC_JPEG_DECODE_SUPPORTED=1",
                                   "-DCONFIG_ESP_ROM_HAS_JPEG_DECODE=0"])):
            with self.subTest(branch=name):
                result = subprocess.run(
                    [*cc, *flags, *defs, "-c",
                     str(ROOT / "main/reterminal_pinyin.c"),
                     "-o", str(Path(self.temp.name) / f"pinyin-{name}.o")],
                    capture_output=True, text=True)
                self.assertEqual(result.returncode, 0,
                                 result.stdout + result.stderr)

    def test_kconfig_option_is_default_on_and_excludes_the_poll_task(self):
        kconfig = (ROOT / "main/Kconfig.projbuild").read_text()
        self.assertIn("config HOMEHUB_RETERMINAL_PINYIN", kconfig)
        start = kconfig.index("config HOMEHUB_RETERMINAL_PINYIN")
        option = kconfig[start:kconfig.index("\n    config ", start + 1)]
        self.assertIn("default y", option)
        # The toggle and the 20 ms poll task are mutually exclusive:
        # a poll loop would undo the v3 battery fix.
        self.assertIn("!HOMEHUB_RETERMINAL_BUTTONS_POLL", option)
        self.assertIn("HOMEHUB_LED_BACKEND_RETERMINAL_UC8179", option)
        self.assertIn("HOMEHUB_LED_BACKEND_RETERMINAL_SPECTRA6", option)

    def test_commands_advertised_and_dispatched_with_the_feature(self):
        noise = (ROOT / "main/noise_control.cpp").read_text()
        start = noise.index("#if CONFIG_HOMEHUB_RETERMINAL_PINYIN")
        advertised = noise[start:noise.index("#endif", start)]
        for command in COMMANDS:
            self.assertIn(f'add_command(commands, "{command}"', advertised)
        app = (ROOT / "main/app.c").read_text()
        start = app.index("static cJSON *on_ws_command(")
        dispatch = app[start:app.index("unsupported command", start)]
        block = dispatch[dispatch.index("#if CONFIG_HOMEHUB_RETERMINAL_PINYIN"):]
        block = block[:block.index("#endif")]
        for command in COMMANDS:
            self.assertIn(f'"{command}"', block)
        # The init call sits after the buttons/power init in app_run().
        self.assertIn("reterminal_pinyin_init();", app)
        init = app.index("reterminal_pinyin_init();")
        self.assertLess(app.index("reterminal_buttons_init();"), init)
        self.assertLess(app.index("reterminal_power_init();"), init)

    def test_pinyin_partition_is_appended_past_existing_partitions(self):
        table = parse_partitions((ROOT / "partitions_reterminal.csv").read_text())
        ptype, subtype, offset, size = table["pinyin"]
        self.assertEqual(ptype, "data")
        self.assertEqual(subtype, "0x42")
        self.assertEqual(offset, 0x500000)
        self.assertEqual(size, 0x40000)
        # Every existing partition keeps its offset and size from
        # partitions.csv: appending must not move one, or flashing
        # the new table would need an erase and a re-pair.
        base = parse_partitions((ROOT / "partitions.csv").read_text())
        for name, row in base.items():
            self.assertEqual(table[name], row, name)
        # No two partitions overlap, and the whole table fits the
        # declared 16 MB flash (sdkconfig.defaults).
        spans = sorted((off, off + sz, name) for _, (_, _, off, sz) in
                       ((n, r) for n, r in table.items()))
        for (a0, a1, an), (b0, b1, bn) in zip(spans, spans[1:]):
            self.assertLessEqual(a1, b0, f"{an} overlaps {bn}")
        self.assertLessEqual(spans[-1][1], 16 * 1024 * 1024)
        # Both reTerminal board profiles use the new table.
        for profile in ("sdkconfig.reterminal-e1001", "sdkconfig.reterminal-e1002"):
            text = (ROOT / "devices" / profile).read_text()
            self.assertIn('CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions_reterminal.csv"',
                          text)

    def test_toggle_is_interrupt_only_and_uses_the_white_buttons(self):
        src = (ROOT / "main/reterminal_pinyin.c").read_text()
        self.assertIn("GPIO_NUM_5", src)  # left white
        self.assertIn("GPIO_NUM_4", src)  # right white
        self.assertIn("gpio_install_isr_service", src)
        self.assertIn("gpio_isr_handler_add", src)
        self.assertIn("gpio_wakeup_enable", src)
        self.assertIn("esp_sleep_enable_gpio_wakeup", src)
        self.assertIn("IRAM_ATTR", src)
        # The green button (GPIO3, pairing/wake/reset) is untouched.
        self.assertNotIn("GPIO_NUM_3", src)
        # No polling task anywhere in this module: the only tasks it
        # creates are the draw task (blocks on a queue) and the save
        # task (blocks on a queue). The poll Kconfig name appears only
        # in the header comment explaining the mutual exclusion.
        self.assertNotIn("pinyin_poll", src)
        self.assertEqual(src.count("xTaskCreate("), 2)
        self.assertIn("xTaskCreate(pinyin_draw_task", src)
        self.assertIn("xTaskCreate(pinyin_save_task", src)
        # Draws go through the existing JPEG decode + e-paper path
        # and serialise with display.draw_file.
        self.assertIn("image_fetch_claim()", src)
        self.assertIn("image_fetch_release()", src)
        self.assertIn("led_status_draw_rect", src)
        self.assertIn("led_status_draw_done()", src)
        # v4.1: the whole draw holds the chip out of light sleep (and
        # at full CPU speed), so a button wake cannot start the
        # refresh while power management is still cycling the chip in
        # and out of sleep (v4: both button-path draws hit the 10 s
        # BUSY timeout, network-path draws took ~2.3 s). The locks
        # are created once in init and acquired/released around every
        # draw; lock creation failing only degrades to v4 behaviour.
        self.assertIn("esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, \"pinyin_draw\"", src)
        self.assertIn("esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, \"pinyin_draw_cpu\"", src)
        self.assertIn("esp_pm_lock_acquire(s_draw_lock)", src)
        self.assertIn("esp_pm_lock_release(s_draw_lock)", src)
        # v4.1: a failed refresh is retried once (re-decoding so the
        # canvas is dirty again) and reported as "refresh_failed"
        # instead of logged as a success.
        self.assertIn("pinyin_refresh_slot", src)
        self.assertIn("pinyin_draw_retry_allowed", src)
        self.assertIn('"refresh_failed"', src)
        self.assertIn("PINYIN_DRAW_MAX_ATTEMPTS", src)
        # Saves reuse the display.draw_file daemon transport.
        self.assertIn('"/fs/raw/"', src)
        self.assertIn('"GET"', src)
        self.assertIn('"Range"', src)
        # Slot writes are CRC-guarded and the header goes last.
        self.assertIn("pinyin_crc32", src)
        self.assertIn("esp_partition_erase_range", src)
        # The build compiles this file and links esp_partition when
        # the option is on.
        cmake = (ROOT / "main/CMakeLists.txt").read_text()
        self.assertIn("reterminal_pinyin.c", cmake)
        self.assertIn("esp_partition", cmake)

    def test_v3_battery_settings_are_untouched(self):
        # Modem sleep + light sleep + their board-profile lines must
        # still be there; v4 adds the toggle on top of v3, it does not
        # replace the battery fix.
        kconfig = (ROOT / "main/Kconfig.projbuild").read_text()
        for option in ("HOMEHUB_RETERMINAL_MODEM_SLEEP",
                       "HOMEHUB_RETERMINAL_LIGHT_SLEEP",
                       "HOMEHUB_RETERMINAL_BUTTONS_POLL"):
            self.assertIn(f"config {option}", kconfig)
        for profile in ("sdkconfig.reterminal-e1001", "sdkconfig.reterminal-e1002"):
            text = (ROOT / "devices" / profile).read_text()
            self.assertIn("CONFIG_HOMEHUB_WIFI_MIN_MODEM=y", text)
            self.assertIn("CONFIG_PM_ENABLE=y", text)
            self.assertIn("CONFIG_FREERTOS_USE_TICKLESS_IDLE=y", text)
        # The poll task stays off by default, as v3 left it.
        poll = kconfig[kconfig.index("config HOMEHUB_RETERMINAL_BUTTONS_POLL"):]
        self.assertIn("default n", poll[:poll.index("\n    config ", 1)])

    def test_refresh_error_propagates_instead_of_a_false_success(self):
        # v4.1: led_status_draw_done returns the panel refresh error,
        # so a timed-out refresh is reported as "refresh_failed" and
        # never moves the shown slot. v4 declared it void and ignored
        # the update's error, logging "showing X" while the screen
        # never changed.
        header = (ROOT / "main/led_status.h").read_text()
        self.assertIn("esp_err_t led_status_draw_done(void);", header)
        # E-paper: the update's error is returned (nothing to show
        # still succeeds; not ready is an error).
        epaper = (ROOT / "main/epaper_status.c").read_text()
        done = epaper[epaper.index("esp_err_t led_status_draw_done(void) {"):]
        done = done[:done.index("\n}\n")]
        self.assertIn("return ESP_ERR_INVALID_STATE;", done)
        self.assertIn("return err;", done)
        self.assertIn("s_panel->update(s_frame, s_shown, true)", done)
        # LCD / MUSE backend: nothing to fail, returns ESP_OK.
        led = (ROOT / "main/led_status.c").read_text()
        done = led[led.index("esp_err_t led_status_draw_done(void) {"):]
        done = done[:done.index("\n}\n")]
        self.assertIn("return ESP_OK;", done)



if __name__ == "__main__":
    unittest.main()
