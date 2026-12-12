/*
 * Decides from the pack voltage whether the robot may start and whether it may go on.
 *
 * It sees the shared + block only: a single driver that lost its own supply wire looks fine here. The sense
 * wire's filter hides dips of about 1 ms.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by BatteryCheck in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_BATTERY_CHECK_H
#define DARUMA_BATTERY_CHECK_H

#include <stdbool.h>
#include <stdint.h>

/* Starting values (docs/wiring.md), to be settled with the sag measured at bring-up. */
#define BATTERY_ARM_MV 10000u /* mean at rest */
#define BATTERY_RUN_MV 9000u  /* mean while running */
#define BATTERY_MIN_MV 7500u  /* any single reading. The regulator needs 7 V, the motor drivers about 6.4 */
#define BATTERY_MAX_MV 13000u /* eight charged cells are 11.6 V: above this the reading is wrong */

#define BATTERY_WINDOW 832 /* control periods, 2 s at 416 Hz */

/* All zero to begin with: the mean then takes most of 2 s to reach BATTERY_ARM_MV. */
typedef struct {
    uint16_t history_mv[BATTERY_WINDOW];
    uint32_t sum_mv;
    uint32_t head; /* index of the oldest reading */
} battery_check_t;

/* One reading per control period, running or not; 0 for a failed one. Doesn't latch. */
void battery_check_add(battery_check_t *b, uint32_t mv);

bool battery_check_may_arm(const battery_check_t *b);

/* False means MOTORS OFF. */
bool battery_check_may_run(const battery_check_t *b);

#endif /* DARUMA_BATTERY_CHECK_H */
