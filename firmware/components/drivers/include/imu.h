/*
 * The LSM6DSOX on SPI, sampling at 416 Hz and waking the control task for every sample. Pins: docs/wiring.md.
 */
#ifndef DARUMA_IMU_H
#define DARUMA_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_regs.h"

typedef struct {
    imu_reading_t reading;
    int64_t time_us; /* when the sensor said it was ready (esp_timer_get_time); for motors_drive */
    uint32_t missed; /* samples that came and went since the last imu_wait */
} imu_sample_t;

/* Sets the sensor up and checks that every setting took. Call once, from the control task: that task gets the
 * samples, and its core the interrupt. Nothing else may set up GPIO interrupts before this, and
 * nothing else may notify that task. Takes about 0.2 s. Returns false if anything failed; imu_wait then
 * always returns false. */
bool imu_init(void);

/* Waits for the next sample. False means MOTORS OFF: none came within about 5 ms (two periods), or it can't
 * be used (see imu_regs_decode), or the accelerometer has stopped. *out is then untouched. The next call
 * tries again. */
bool imu_wait(imu_sample_t *out);

#endif /* DARUMA_IMU_H */
