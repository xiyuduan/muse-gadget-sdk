/* Host harness for the two-image pinyin toggle: compiles
 * main/reterminal_pinyin_logic.h with no ESP-IDF and checks the
 * CRC-32, the flash slot header, the slot layout and the toggle
 * state machine. Exit 0 (printing "ok") only if every case passes. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "reterminal_pinyin_logic.h"

int main(void) {
    // 1. CRC-32 test vector: "123456789" -> 0xCBF43926.
    assert(pinyin_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    assert(pinyin_crc32(NULL, 0) == 0);
    assert(pinyin_crc32((const uint8_t *)"", 0) == 0);

    // 2. Header pack/parse round-trip, both slots.
    for (uint8_t slot = 0; slot < PINYIN_SLOT_COUNT; slot++) {
        uint8_t raw[PINYIN_HEADER_BYTES];
        uint8_t image[8] = {0xFF, 0xD8, 0xFF, 0xE0, 1, 2, 3, 4};
        uint32_t crc = pinyin_crc32(image, sizeof(image));
        pinyin_header_pack(raw, slot, (uint32_t)sizeof(image), crc);
        pinyin_header_t hdr;
        assert(pinyin_header_parse(raw, slot, &hdr));
        assert(hdr.version == PINYIN_VERSION);
        assert(hdr.slot == slot);
        assert(hdr.len == sizeof(image));
        assert(hdr.crc == crc);
        // The CRC is checked against the image, not the header, so a
        // one-byte change in the image must be caught by the caller:
        // a wrong CRC in the header still parses, but the image
        // comparison fails.
        assert(pinyin_crc32(image, sizeof(image)) == crc);
        image[7] ^= 0xFF;
        assert(pinyin_crc32(image, sizeof(image)) != crc);
    }

    // 3. A bad header is rejected for every field.
    {
        uint8_t raw[PINYIN_HEADER_BYTES];
        pinyin_header_pack(raw, 0, 100, 0x12345678u);
        pinyin_header_t hdr;
        raw[0] ^= 0xFF;  // bad magic
        assert(!pinyin_header_parse(raw, 0, &hdr));
        pinyin_header_pack(raw, 0, 100, 0x12345678u);
        raw[4] = 99;  // bad version
        assert(!pinyin_header_parse(raw, 0, &hdr));
        pinyin_header_pack(raw, 0, 100, 0x12345678u);
        raw[5] = 1;  // header is for slot 1, parsed as slot 0
        assert(!pinyin_header_parse(raw, 0, &hdr));
        assert(pinyin_header_parse(raw, 1, &hdr));
        // A length past the slot capacity is rejected even though the
        // magic and version are fine.
        pinyin_header_pack(raw, 0, 100, 0x12345678u);
        raw[8] = 0x00;
        raw[9] = 0x00;
        raw[10] = 0x03;
        raw[11] = 0x00;  // len 196608 > 131056
        assert(!pinyin_header_parse(raw, 0, &hdr));
        // A zero length is also not a saved image.
        pinyin_header_pack(raw, 0, 0, 0x00000000u);
        assert(!pinyin_header_parse(raw, 0, &hdr));
        // (The parser takes a full 16-byte header by contract; the
        // firmware always reads exactly PINYIN_HEADER_BYTES from
        // flash, so a short buffer cannot reach it.)
    }

    // 4. Slot layout: two 128 KB slots inside the 256 KB partition,
    // no overlap, no gap.
    assert(PINYIN_PARTITION_SIZE == 256 * 1024);
    assert(pinyin_slot_offset(0) == 0);
    assert(pinyin_slot_offset(1) == PINYIN_SLOT_SIZE);
    assert(pinyin_slot_offset(1) + PINYIN_SLOT_SIZE == PINYIN_PARTITION_SIZE);
    assert(PINYIN_MAX_IMAGE_BYTES == PINYIN_SLOT_SIZE - PINYIN_HEADER_BYTES);
    assert(PINYIN_MAX_IMAGE_BYTES > 48000);  // a ~48 KB card fits

    // 5. Toggle state machine: shown without, both saved.
    pinyin_toggle_state_t s;
    pinyin_toggle_state_init(&s, PINYIN_SLOT_WITHOUT, true, true);
    assert(pinyin_toggle_target(&s, 1000) == PINYIN_SLOT_WITH);
    pinyin_toggle_accept(&s, PINYIN_SLOT_WITH, 1000);
    assert(s.shown == PINYIN_SLOT_WITH);
    // 50 ms later is still bounce: ignored.
    assert(pinyin_toggle_target(&s, 1049) == -1);
    // 100 ms later is a real second press: flips back.
    assert(pinyin_toggle_target(&s, 1100) == PINYIN_SLOT_WITHOUT);
    pinyin_toggle_accept(&s, PINYIN_SLOT_WITHOUT, 1100);
    assert(s.shown == PINYIN_SLOT_WITHOUT);
    // A failed draw must not move the shown slot or the debounce
    // clock: the same press retried still flips.
    assert(pinyin_toggle_target(&s, 1200) == PINYIN_SLOT_WITH);
    assert(s.shown == PINYIN_SLOT_WITHOUT);
    assert(s.last_toggle_ms == 1100);

    // 6. An unsaved target is never offered.
    pinyin_toggle_state_init(&s, PINYIN_SLOT_WITHOUT, true, false);
    assert(pinyin_toggle_target(&s, 1000) == -1);
    assert(s.shown == PINYIN_SLOT_WITHOUT);
    // Shown with, only with saved: nothing to flip to.
    pinyin_toggle_state_init(&s, PINYIN_SLOT_WITH, false, true);
    assert(pinyin_toggle_target(&s, 1000) == -1);
    // Shown with, both saved: flips back to without.
    pinyin_toggle_state_init(&s, PINYIN_SLOT_WITH, true, true);
    assert(pinyin_toggle_target(&s, 1000) == PINYIN_SLOT_WITHOUT);
    // Nothing saved at all: no toggle, shown stays -1.
    pinyin_toggle_state_init(&s, -1, false, false);
    assert(pinyin_toggle_target(&s, 1000) == -1);
    assert(s.shown == -1);

    // 7. Draw retries (v4.1): only a failed e-paper refresh is
    // retried, once; any other failure fails the same way twice.
    assert(PINYIN_DRAW_MAX_ATTEMPTS == 2);
    assert(pinyin_draw_retry_allowed("refresh_failed", 0));
    assert(!pinyin_draw_retry_allowed("refresh_failed", 1));
    assert(!pinyin_draw_retry_allowed("not_saved", 0));
    assert(!pinyin_draw_retry_allowed("invalid_image", 0));
    assert(!pinyin_draw_retry_allowed("busy", 0));
    assert(!pinyin_draw_retry_allowed(NULL, 0));

    printf("ok\n");
    return 0;
}
