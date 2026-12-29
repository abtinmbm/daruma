/*
 * Catches wheels that stay fast for too long. Off the ground (lifted, or held in the hands) the wheels can't
 * move the body, so the controller takes them to full speed and keeps them there, even with the robot upright
 * again. The tilt limit doesn't see that.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by RunawayCheck in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_RUNAWAY_CHECK_H
#define DARUMA_RUNAWAY_CHECK_H

#include <stdbool.h>
#include <stdint.h>

/* Starting values. In simulation a robot that recovers from a push is this fast for 0.65 s at most, and free
 * wheels reach about 0.9 m/s. To be looked at again before the robot is made to drive around. */
#define RUNAWAY_CHECK_SPEED_M_S 0.5f
#define RUNAWAY_CHECK_PERIODS 416u /* control periods, 1 s at 416 Hz */

typedef struct {
    uint32_t periods; /* too fast for this long */
} runaway_check_t;

/* Call on each arming. */
void runaway_check_init(runaway_check_t *r);

/* One control period, with the speed over the ground. False means MOTORS OFF. Doesn't latch. */
bool runaway_check_step(runaway_check_t *r, float speed);

#endif /* DARUMA_RUNAWAY_CHECK_H */
