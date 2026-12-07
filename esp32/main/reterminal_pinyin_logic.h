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

// Pure logic for the two-image pinyin toggle. No ESP-IDF dependency, so
// the host tests can compile and run it directly.
//
// The device keeps exactly two 800x480 JPEGs in a dedicated flash
// partition ("pinyin", 256 KB): slot 0 is the current character without
// pinyin, slot 1 the same character with pinyin. The kids look at the
// no-pinyin image first; a white-button press shows the pinyin image,
// the next press hides it again. Only the current character's pair is
// stored (~100 KB); all 1,000 characters stay in the app / Google
// Drive, and Muse sends a new pair when the character changes, so no
// SD card is needed (the 32 MB flash holds two images easily; it could
// never hold all 1,000 x 2).
//
// Each slot starts with a 16-byte header (magic, version, slot id,
// image length, CRC32 of the image). A slot is only trusted when the
// header checks out AND the CRC of the stored bytes matches, so a
// save interrupted by a power cut leaves an honestly empty slot
// instead of a torn image on screen. The header is written last,
// after the image bytes, for the same reason.

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Partition layout (partitions_reterminal.csv): 256 KB at 0x500000,
// inside the declared 16 MB flash, past the end of prod_bak (0x422000)
// and clear of every existing partition.
#define PINYIN_PARTITION_SIZE (256 * 1024)
#define PINYIN_SLOT_SIZE (128 * 1024)
#define PINYIN_SLOT_WITHOUT 0
#define PINYIN_SLOT_WITH 1
#define PINYIN_SLOT_COUNT 2
#define PINYIN_HEADER_BYTES 16
#define PINYIN_VERSION 1
// Largest JPEG a slot takes: header + image must fit the slot.
#define PINYIN_MAX_IMAGE_BYTES (PINYIN_SLOT_SIZE - PINYIN_HEADER_BYTES)

// Contact bounce is a few ms of chatter; ignore further edges this
// long after an accepted press (same 50 ms as the v1/v2 poll
// debounce, reterminal_buttons_logic.h).
#define PINYIN_DEBOUNCE_MS 50

static inline size_t pinyin_slot_offset(int slot) {
    return (size_t)slot * PINYIN_SLOT_SIZE;
}

static inline int pinyin_other_slot(int slot) {
    return slot == PINYIN_SLOT_WITHOUT ? PINYIN_SLOT_WITH : PINYIN_SLOT_WITHOUT;
}

// CRC-32 (ISO-HDLC, poly 0xEDB88320, init/final xor 0xFFFFFFFF).
// Bitwise, no table: a 48 KB image is ~400k iterations, trivial here,
// and it keeps this header free of any IDF dependency.
static inline uint32_t pinyin_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

typedef struct {
    uint8_t version;
    uint8_t slot;
    uint32_t len;
    uint32_t crc;
} pinyin_header_t;

// Pack a slot header into 16 bytes, little-endian.
static inline void pinyin_header_pack(uint8_t out[PINYIN_HEADER_BYTES], uint8_t slot,
                                      uint32_t len, uint32_t crc) {
    out[0] = 'P';
    out[1] = 'I';
    out[2] = 'N';
    out[3] = 'Y';
    out[4] = PINYIN_VERSION;
    out[5] = slot;
    out[6] = 0;
    out[7] = 0;
    out[8] = (uint8_t)len;
    out[9] = (uint8_t)(len >> 8);
    out[10] = (uint8_t)(len >> 16);
    out[11] = (uint8_t)(len >> 24);
    out[12] = (uint8_t)crc;
    out[13] = (uint8_t)(crc >> 8);
    out[14] = (uint8_t)(crc >> 16);
    out[15] = (uint8_t)(crc >> 24);
}

// Parse and check a stored header. False when the magic, version,
// slot id or length is wrong; the caller must still check the CRC
// against the stored image bytes.
static inline bool pinyin_header_parse(const uint8_t in[PINYIN_HEADER_BYTES],
                                       uint8_t expect_slot, pinyin_header_t *hdr) {
    if (in[0] != 'P' || in[1] != 'I' || in[2] != 'N' || in[3] != 'Y') return false;
    if (in[4] != PINYIN_VERSION) return false;
    if (in[5] != expect_slot) return false;
    if (in[6] != 0 || in[7] != 0) return false;
    hdr->version = in[4];
    hdr->slot = in[5];
    hdr->len = (uint32_t)in[8] | ((uint32_t)in[9] << 8) | ((uint32_t)in[10] << 16) |
               ((uint32_t)in[11] << 24);
    hdr->crc = (uint32_t)in[12] | ((uint32_t)in[13] << 8) | ((uint32_t)in[14] << 16) |
               ((uint32_t)in[15] << 24);
    if (hdr->len == 0 || hdr->len > PINYIN_MAX_IMAGE_BYTES) return false;
    return true;
}

// Toggle state, owned by the draw task. `shown` is the slot on screen
// now, or -1 when nothing is stored; `saved` says which slots hold a
// valid image. `last_toggle_ms` is the press time of the last accepted
// toggle, -1 when none has happened yet.
typedef struct {
    int shown;
    bool saved[PINYIN_SLOT_COUNT];
    int64_t last_toggle_ms;
} pinyin_toggle_state_t;

static inline void pinyin_toggle_state_init(pinyin_toggle_state_t *s, int shown,
                                            bool without_saved, bool with_saved) {
    s->shown = shown;
    s->saved[PINYIN_SLOT_WITHOUT] = without_saved;
    s->saved[PINYIN_SLOT_WITH] = with_saved;
    s->last_toggle_ms = -1;
}

// Which slot a press at now_ms (monotonic milliseconds, e.g.
// esp_timer_get_time() / 1000, stamped in the ISR) would show, or -1
// to ignore it: edges inside the debounce window after an accepted
// press are contact bounce, and a press whose other slot holds no
// image has nothing to show. Does not mutate the state.
static inline int pinyin_toggle_target(const pinyin_toggle_state_t *s, int64_t now_ms) {
    if (s->shown < 0) return -1;
    if (s->last_toggle_ms >= 0 && now_ms - s->last_toggle_ms < PINYIN_DEBOUNCE_MS) {
        return -1;
    }
    int other = pinyin_other_slot(s->shown);
    if (!s->saved[other]) return -1;
    return other;
}

// Record that `target` was drawn for a press at press_ms: the debounce
// window runs from the press itself, not from when the (slow, ~2 s)
// e-paper draw finished, so a second real press 100 ms later is still
// accepted even though its draw was queued behind the first.
static inline void pinyin_toggle_accept(pinyin_toggle_state_t *s, int target,
                                        int64_t press_ms) {
    s->shown = target;
    s->last_toggle_ms = press_ms;
}

// Draw retries (v4.1). A draw that failed on the e-paper refresh is
// retried once: the first attempt can lose the race with the wake
// transition out of light sleep (v4 bug: both button-path draws hit
// the 10 s BUSY timeout while network-path draws took ~2.3 s), and by
// the second attempt the chip is fully awake and the panel gets a
// fresh reset. Any other failure (empty slot, bad image, out of
// memory, busy claim) fails the same way twice, so it is not retried.
#define PINYIN_DRAW_MAX_ATTEMPTS 2

static inline bool pinyin_draw_retry_allowed(const char *err, int attempt) {
    return err != NULL && strcmp(err, "refresh_failed") == 0 &&
           attempt + 1 < PINYIN_DRAW_MAX_ATTEMPTS;
}
