#include "runaway_check.h"

#include <math.h>

void runaway_check_init(runaway_check_t *r) {
    r->periods = 0u;
}

bool runaway_check_step(runaway_check_t *r, float speed) {
    /* Written so that a NaN speed counts as too fast. */
    r->periods = fabsf(speed) <= RUNAWAY_CHECK_SPEED_M_S ? 0u : r->periods + 1u;
    return r->periods < RUNAWAY_CHECK_PERIODS;
}
