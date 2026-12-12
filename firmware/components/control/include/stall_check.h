/*
 * Catches a wheel that stays still under a high voltage: a blocked wheel, or a driver, motor or encoder that
 * has stopped working. The wheel check can't see these while the other wheel is slow too.
 *
 * A fault needs the voltage to stay high for the whole time, so a dead part goes unseen while the robot
 * balances quietly.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by StallCheck in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_STALL_CHECK_H
#define DARUMA_STALL_CHECK_H

#include <stdbool.h>
#include <stdint.h>

/* Starting values from the motor model: at 4 V a free wheel turns about 1100 counts in this time. */
#define STALL_CHECK_VOLTS 4.0f
#define STALL_CHECK_PERIODS 208u /* control periods, 0.5 s at 416 Hz */
#define STALL_CHECK_COUNTS 20u   /* 5 degrees of wheel */

typedef struct {
    uint32_t left, right; /* counts when the time started */
    uint32_t periods;     /* high voltage and no movement for this long */
} stall_check_t;

/* Call on each arming. */
void stall_check_init(stall_check_t *s);

/* One control period, with the voltage both motors get. False means MOTORS OFF. Doesn't latch. */
bool stall_check_step(stall_check_t *s, float volts, int32_t left, int32_t right);

#endif /* DARUMA_STALL_CHECK_H */
