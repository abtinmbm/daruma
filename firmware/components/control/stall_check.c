#include "stall_check.h"

#include <math.h>

/* Unsigned, so a counter wrap-around still gives the right small distance. */
static bool moved(uint32_t from, uint32_t to) {
    uint32_t forward = to - from;
    uint32_t backward = from - to;
    return (forward < backward ? forward : backward) >= STALL_CHECK_COUNTS;
}

void stall_check_init(stall_check_t *s) {
    *s = (stall_check_t){0};
}

bool stall_check_step(stall_check_t *s, float volts, int32_t left, int32_t right) {
    if (!(fabsf(volts) >= STALL_CHECK_VOLTS)) {
        s->periods = 0u;
        return true;
    }
    /* Each wheel on its own: one turning doesn't excuse the other, so restart only when both have moved. */
    if (s->periods == 0u || (moved(s->left, (uint32_t)left) && moved(s->right, (uint32_t)right))) {
        s->left = (uint32_t)left;
        s->right = (uint32_t)right;
        s->periods = 0u;
    }
    s->periods++;
    return s->periods < STALL_CHECK_PERIODS;
}
