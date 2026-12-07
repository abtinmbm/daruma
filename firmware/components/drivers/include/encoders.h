/*
 * The two wheel encoders, counted in hardware (PCNT). Pins: docs/wiring.md.
 */
#ifndef DARUMA_ENCODERS_H
#define DARUMA_ENCODERS_H

#include <stdbool.h>
#include <stdint.h>

/* Starts counting from 0. Call once at boot. Returns false if the counters couldn't be set up; every read
 * then fails, so the motors must not be armed. */
bool encoders_init(void);

/*
 * Counts since boot for each wheel, turned relative to the body, positive = the robot moves forward.
 * Continuous 32-bit counts, as speed_est_update needs. Returns false, leaving both untouched, if not set up.
 *
 * Can't tell an unplugged encoder from a wheel that isn't turning.
 */
bool encoders_read(int32_t *left, int32_t *right);

#endif /* DARUMA_ENCODERS_H */
