/*
 * Catches one wheel doing something the other isn't. Both motors always get the same voltage (the robot
 * doesn't steer), so a large speed difference means a fault on one side: a driver input wire that came off
 * (while braking, that is full drive), a driver without supply, a broken motor lead or a dead encoder.
 *
 * It sees a fault only once the wheels turn about 10 rad/s apart, so it limits a runaway, it doesn't prevent
 * the first jerk. Quiet balancing is slower than that, so a dead encoder, driver or motor lead can go unseen
 * until the robot moves. It can't see the same fault on both sides. A wheel off the ground, wheel slip or a
 * hard off-centre push can also trip it.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by WheelCheck in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_WHEEL_CHECK_H
#define DARUMA_WHEEL_CHECK_H

#include <stdbool.h>
#include <stdint.h>

#define WHEEL_CHECK_WINDOW 8 /* control periods, 19 ms at 416 Hz */
/* Counts the wheels may move apart within the window: about 10 rad/s, or the robot turning at 100 deg/s.
 * Starting value from the motor model, which has no turning: only a centred push is checked in simulation.
 * Read `largest` after each run at bring-up before settling it. */
#define WHEEL_CHECK_MAX_COUNTS 40u

typedef struct {
    uint32_t history[WHEEL_CHECK_WINDOW]; /* left - right at the last readings */
    uint32_t head;                        /* index of the oldest one */
    uint32_t largest;                     /* counts moved apart within a window, since wheel_check_init */
    bool ok;                              /* false = faulted; only wheel_check_init clears it */
} wheel_check_t;

/* Call on each arming with the current readings from encoders_read. */
void wheel_check_init(wheel_check_t *w, int32_t left, int32_t right);

/* One control period. False means MOTORS OFF, and stays false until wheel_check_init. */
bool wheel_check_step(wheel_check_t *w, int32_t left, int32_t right);

#endif /* DARUMA_WHEEL_CHECK_H */
