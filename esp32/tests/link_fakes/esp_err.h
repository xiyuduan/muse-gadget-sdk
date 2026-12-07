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

// Host fake for esp_err.h, for the harnesses that include the real
// main/led_status.h (led_status_draw_done returns esp_err_t since
// v4.1). The macros are #ifndef-guarded: link_fakes/nvs.h and
// esp_http_client.h already define ESP_OK / ESP_FAIL with different
// spellings, and a redefinition to different tokens would fail
// under -Werror; the first definition in a translation unit wins.
// The typedef is spelled identically everywhere, which C11 allows
// to repeat.

#pragma once

typedef int esp_err_t;
#ifndef ESP_OK
#define ESP_OK 0
#endif
#ifndef ESP_FAIL
#define ESP_FAIL -1
#endif
#ifndef ESP_ERR_NO_MEM
#define ESP_ERR_NO_MEM 0x101
#endif
#ifndef ESP_ERR_INVALID_ARG
#define ESP_ERR_INVALID_ARG 0x102
#endif
#ifndef ESP_ERR_INVALID_STATE
#define ESP_ERR_INVALID_STATE 0x103
#endif
#ifndef ESP_ERR_NOT_FOUND
#define ESP_ERR_NOT_FOUND 0x105
#endif
#ifndef ESP_ERR_TIMEOUT
#define ESP_ERR_TIMEOUT 0x107
#endif

// Declared only, not defined: the harnesses that link a binary
// (e.g. link_image_fetch_harness.c) define it themselves, and
// esp_http_client.h declares it identically.
const char *esp_err_to_name(esp_err_t err);
