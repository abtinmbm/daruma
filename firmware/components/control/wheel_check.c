#include "wheel_check.h"

void wheel_check_init(wheel_check_t *w, int32_t left, int32_t right) {
    for (int i = 0; i < WHEEL_CHECK_WINDOW; i++) {
        w->history[i] = (uint32_t)left - (uint32_t)right;
    }
    w->head = 0u;
    w->largest = 0u;
    w->ok = true;
}

bool wheel_check_step(wheel_check_t *w, int32_t left, int32_t right) {
    /* Unsigned, so a counter wrap-around still gives the right small difference. */
    uint32_t apart = (uint32_t)left - (uint32_t)right;
    int32_t moved = (int32_t)(apart - w->history[w->head]);
    w->history[w->head] = apart;
    w->head = (w->head + 1u) % WHEEL_CHECK_WINDOW;
    uint32_t distance = moved < 0 ? 0u - (uint32_t)moved : (uint32_t)moved;
    w->largest = distance > w->largest ? distance : w->largest;
    if (distance > WHEEL_CHECK_MAX_COUNTS) {
        w->ok = false;
    }
    return w->ok;
}
