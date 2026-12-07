#include "motor_pwm.h"

#include <math.h>

bool motor_pwm_from_volts(float volts, float v_battery, uint32_t duty_max, motor_pwm_t *out) {
    if (!isfinite(volts) || !(v_battery >= MOTOR_PWM_MIN_BATTERY_V && v_battery <= MOTOR_PWM_MAX_BATTERY_V)) {
        return false;
    }
    float drive = fabsf(volts) / v_battery;
    if (!(drive < 1.0f)) {
        drive = 1.0f;
    }
    uint32_t braking = duty_max - (uint32_t)(drive * (float)duty_max + 0.5f);
    if (volts >= 0.0f) {
        *out = (motor_pwm_t){.in1 = duty_max, .in2 = braking};
    } else {
        *out = (motor_pwm_t){.in1 = braking, .in2 = duty_max};
    }
    return true;
}
