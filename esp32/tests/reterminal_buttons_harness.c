/* Host harness for the white-button debounce logic: compiles
 * main/reterminal_buttons_logic.h with no ESP-IDF, feeds it level
 * sequences in milliseconds, and checks it fires exactly once per
 * real press. Exit 0 (printing "ok") only if every case passes. */
#include <assert.h>
#include <stdio.h>

#include "reterminal_buttons_logic.h"

static int fire_count(reterminal_button_state_t *s, const int *levels,
                      int n, int step_ms) {
    int fires = 0;
    for (int i = 0; i < n; i++) {
        if (reterminal_button_step(s, levels[i], (int64_t)i * step_ms)) fires++;
    }
    return fires;
}

int main(void) {
    reterminal_button_state_t s;
    // 1. Clean press, held 200 ms: exactly one fire, at ~50 ms.
    reterminal_button_state_init(&s);
    {
        int levels[20];
        for (int i = 0; i < 20; i++) levels[i] = (i >= 2 && i < 12);
        assert(fire_count(&s, levels, 20, 20) == 1);
    }
    // 2. Contact bounce: low for 20 ms, high, low, then a real hold.
    // The 20 ms flick must not fire; the hold after it fires once.
    reterminal_button_state_init(&s);
    {
        int levels[20] = {0, 1, 0, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
        assert(fire_count(&s, levels, 20, 20) == 1);
    }
    // 3. Long hold (2 s): still exactly one fire, no repeats.
    reterminal_button_state_init(&s);
    {
        int levels[100];
        for (int i = 0; i < 100; i++) levels[i] = 1;
        assert(fire_count(&s, levels, 100, 20) == 1);
    }
    // 4. Two separate presses: two fires.
    reterminal_button_state_init(&s);
    {
        int levels[30];
        for (int i = 0; i < 30; i++) levels[i] = (i >= 1 && i < 6) || (i >= 12 && i < 18);
        assert(fire_count(&s, levels, 30, 20) == 2);
    }
    // 5. A flick shorter than the 50 ms debounce: no fire at all.
    reterminal_button_state_init(&s);
    {
        int levels[10] = {0, 1, 1, 0, 0, 0, 0, 0, 0, 0};
        assert(fire_count(&s, levels, 10, 20) == 0);
    }
    printf("ok\n");
    return 0;
}
