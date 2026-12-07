/*
 * Motor voltage to DRV8871 input duties, for drive/brake PWM: one input stays high and the other is high for
 * the part of each period that brakes, so the motor is driven for 1 - duty of the time.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by motor_duties in sim/src/daruma/controllers.py.
 */
#ifndef DARUMA_MOTOR_PWM_H
#define DARUMA_MOTOR_PWM_H

#include <stdbool.h>
#include <stdint.h>

/* A battery reading outside this is a broken reading. Believing a very low one would turn every command into
 * full drive. */
#define MOTOR_PWM_MIN_BATTERY_V 6.0f
#define MOTOR_PWM_MAX_BATTERY_V 13.0f

/* Time each input is high per PWM period, 0..duty_max. Both at duty_max is a brake. Both at 0 is motor off,
 * which motor_pwm_from_volts never produces: turning off is a separate operation (motors_off). */
typedef struct {
    uint32_t in1;
    uint32_t in2;
} motor_pwm_t;

/*
 * volts: wanted average motor voltage, positive = forward; limited to what the battery has.
 * Returns false, leaving *out untouched, if volts isn't finite or v_battery isn't plausible: the
 * caller must turn the motors off.
 */
bool motor_pwm_from_volts(float volts, float v_battery, uint32_t duty_max, motor_pwm_t *out);

#endif /* DARUMA_MOTOR_PWM_H */
