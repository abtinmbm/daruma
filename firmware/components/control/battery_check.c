#include "battery_check.h"

static bool plausible(const battery_check_t *b) {
    uint32_t last_mv = b->history_mv[(b->head + BATTERY_WINDOW - 1u) % BATTERY_WINDOW];
    return last_mv >= BATTERY_MIN_MV && last_mv <= BATTERY_MAX_MV;
}

void battery_check_add(battery_check_t *b, uint32_t mv) {
    uint16_t kept = mv > UINT16_MAX ? UINT16_MAX : (uint16_t)mv;
    b->sum_mv = b->sum_mv - b->history_mv[b->head] + kept;
    b->history_mv[b->head] = kept;
    b->head = (b->head + 1u) % BATTERY_WINDOW;
}

bool battery_check_may_arm(const battery_check_t *b) {
    return plausible(b) && b->sum_mv >= BATTERY_ARM_MV * BATTERY_WINDOW;
}

bool battery_check_may_run(const battery_check_t *b) {
    return plausible(b) && b->sum_mv >= BATTERY_RUN_MV * BATTERY_WINDOW;
}
