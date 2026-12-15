/*
 * The whole balance controller for one control period: tilt filter, wheel speed, outer speed loop, inner
 * angle loop. Returns a motor voltage, or refuses to.
 *
 * Plain C99 with no ESP-IDF dependency; mirrored by BalanceController in sim/src/daruma/controllers.py and
 * checked bit for bit on the host.
 */
#ifndef DARUMA_BALANCE_H
#define DARUMA_BALANCE_H

#include <stdbool.h>
#include <stdint.h>

#include "comp_filter.h"
#include "pid.h"
#include "speed_est.h"

#define BALANCE_MAX_TILT_RAD 0.7853982f /* 45 degrees: past this the robot has fallen */
#define BALANCE_MAX_SPEED_M_S 3.0f      /* about 2.5 times what the motors can reach: an encoder fault */

typedef struct {
    float angle_kp;
    float angle_ki;
    float angle_kd;
    float speed_kp;
    float speed_ki;
    float max_lean; /* rad, limit on the lean setpoint */
    float v_max;    /* V, limit on the motor voltage */
    float tau_s;    /* tilt filter time constant */
    float dt;       /* control period in seconds */
    float rad_per_count;
    float r_wheel;         /* m */
    uint32_t speed_window; /* control periods the wheel speed is differenced over */
} balance_config_t;

typedef struct {
    comp_filter_t tilt;
    speed_est_t wheel;
    pid_ctrl_t speed;
    pid_ctrl_t angle;
    float dt;
    float r_wheel;
    float ground_speed; /* m/s and rad, from the last step, for telemetry */
    float lean_ref;
    bool ok; /* false = faulted; only balance_init clears it */
} balance_t;

/* Whether balance_init would take these settings: all finite, with the right signs, and max_lean below the
 * tilt limit. */
bool balance_config_ok(const balance_config_t *cfg);

/*
 * Starts from rest with every state cleared. Call on each arming. accel_angle: current tilt from
 * comp_filter_accel_angle. counts: current encoder reading (see speed_est_update).
 * Returns false, and stays faulted, if balance_config_ok says no or the robot isn't within
 * BALANCE_MAX_TILT_RAD of upright.
 */
bool balance_init(balance_t *b, const balance_config_t *cfg, float accel_angle, int32_t counts);

/*
 * One control period. gyro_rate, accel_angle: as for comp_filter_update. speed_ref: wanted ground speed, m/s.
 * Returns true and sets *volts (positive = forward). Returns false and sets *volts to 0 on a non-finite input
 * or result, or a tilt or speed past its limit, and on every call after that until balance_init.
 *
 * False means MOTORS OFF: the caller must drive all four driver inputs low. It must not turn the 0 V into a
 * PWM duty, because 0 V while armed is a brake.
 */
bool balance_step(balance_t *b, float gyro_rate, float accel_angle, int32_t counts, float speed_ref,
                  float *volts);

/* Latches motors off for a fault the caller found (IMU error, low battery, missed deadline...), until
 * balance_init. */
void balance_fault(balance_t *b);

#endif /* DARUMA_BALANCE_H */
