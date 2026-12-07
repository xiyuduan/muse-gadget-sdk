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

// Pure debounce / edge logic for one active-low button. No ESP-IDF
// dependency, so the host tests can compile and run it directly.
//
// A press fires exactly once, 50 ms after the level first goes low, and
// only after the level has stayed low that whole time, so contact bounce
// (a few ms of chatter) never double-fires. A long hold is still one
// press. The button re-arms only after it has been released, so a press
// shorter than 50 ms (a flick, not a press) is ignored.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define RETERMINAL_BUTTON_DEBOUNCE_MS 50

typedef struct {
    bool armed;            // true once the level has been seen high
    bool fired;            // true once this press has already fired
    int64_t low_since_ms;  // -1 when the level is high
} reterminal_button_state_t;

static inline void reterminal_button_state_init(reterminal_button_state_t *s) {
    s->armed = true;
    s->fired = false;
    s->low_since_ms = -1;
}

// level_low: true while the pin reads low (pressed, active-low).
// now_ms: monotonic milliseconds, e.g. esp_timer_get_time() / 1000.
// Returns true exactly once per press, at the debounce instant.
static inline bool reterminal_button_step(reterminal_button_state_t *s,
                                          bool level_low, int64_t now_ms) {
    if (!level_low) {
        s->low_since_ms = -1;
        s->fired = false;
        s->armed = true;
        return false;
    }
    if (!s->armed || s->fired) return false;
    if (s->low_since_ms < 0) {
        s->low_since_ms = now_ms;
        return false;
    }
    if (now_ms - s->low_since_ms >= RETERMINAL_BUTTON_DEBOUNCE_MS) {
        s->fired = true;
        return true;
    }
    return false;
}
