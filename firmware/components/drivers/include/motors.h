/*
 * The two DRV8871 motor drivers. Pins: docs/wiring.md.
 *
 * Off means all four driver inputs low (coast, then sleep). It is never "duty 0": while armed, one input is
 * held high, and the other at zero duty is full drive.
 */
#ifndef DARUMA_MOTORS_H
#define DARUMA_MOTORS_H

#include <stdbool.h>

/* Holds all four inputs low, then sets up the PWM with the motors still off. Call first thing at boot, once,
 * before any other function here. Returns false if the PWM couldn't be set up; the motors then stay off for
 * good. */
bool motors_init(void);

/* Turns the motors off and latches them off. Safe from any task, at any time; not from an ISR. */
void motors_off(void);

/* Clears the latch. Only for the arm button: call it once when the button is pressed, then check that it is
 * safe to arm, then motors_arm. A motors_off in between wins. */
void motors_clear_fault(void);

/* Wakes the drivers, braking. Returns false, with the motors off, if latched. The drivers need 55 us before
 * they respond, so the first motors_drive belongs to the next control period. */
bool motors_arm(void);

/* Sets both motor voltages, positive = the robot moves forward. Returns false, with the motors off, if not
 * armed or if a value isn't usable. While armed it must be called every control period: 10 ms without it
 * turns the motors off. */
bool motors_drive(float left_volts, float right_volts, float v_battery);

#endif /* DARUMA_MOTORS_H */
