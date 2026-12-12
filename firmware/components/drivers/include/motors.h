/*
 * The two DRV8871 motor drivers. Pins: docs/wiring.md.
 *
 * Off means all four driver inputs low (coast, then sleep). It is never "duty 0": while armed, one input is
 * held high, and the other at zero duty is full drive.
 */
#ifndef DARUMA_MOTORS_H
#define DARUMA_MOTORS_H

#include <stdbool.h>
#include <stdint.h>

/* Holds all four inputs low, then sets up the PWM with the motors still off. Call first thing at boot, once,
 * before any other function here. Returns false if the PWM couldn't be set up; the motors then stay off for
 * good. */
bool motors_init(void);

/* Turns the motors off and latches them off. Safe from any task, at any time; not from an ISR. */
void motors_off(void);

/* Clears the latch. Only for the arm button: call it once when the button is pressed, then check that it is
 * safe to arm, then motors_arm. A motors_off in between wins. */
void motors_clear_fault(void);

/* Allows motors_drive. Returns false, with the motors off, if latched or already armed. The driver inputs
 * stay low until the first motors_drive, and the drivers take about 55 us to respond to that one.
 * After arming, wait for the next IMU sample: motors_drive with the current one turns the motors off again.
 */
bool motors_arm(void);

/* Sets both motor voltages, positive = the robot moves forward. sample_us is when the IMU sample behind this
 * command was taken (esp_timer_get_time). Returns false, with the motors off, if:
 * - not armed, or a value isn't usable;
 * - the sample is more than 5 ms old, was used before, or is from before motors_arm: a command worked out
 *   before a stop can't drive after re-arming;
 * - it comes 9 ms or more after the last one, or after motors_arm. Without any call the motors are turned off
 *   within 10 ms, or later if ESP-IDF's timer task is held up. */
bool motors_drive(float left_volts, float right_volts, float v_battery, int64_t sample_us);

#endif /* DARUMA_MOTORS_H */
