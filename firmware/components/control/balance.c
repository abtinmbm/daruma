#include "balance.h"

#include <math.h>

static bool finite_not_negative(float v) {
    return isfinite(v) && v >= 0.0f;
}

bool balance_config_ok(const balance_config_t *c) {
    /* A wrong-signed gain would drive the robot into the fall; without angle_kp it can't balance. */
    bool gains = finite_not_negative(c->angle_kp) && c->angle_kp > 0.0f && finite_not_negative(c->angle_ki) &&
                 finite_not_negative(c->angle_kd) && finite_not_negative(c->speed_kp) &&
                 finite_not_negative(c->speed_ki);
    bool limits =
        c->max_lean > 0.0f && c->max_lean < BALANCE_MAX_TILT_RAD && isfinite(c->v_max) && c->v_max > 0.0f;
    bool scales = isfinite(c->tau_s) && c->tau_s >= 0.0f && isfinite(c->dt) && c->dt > 0.0f &&
                  isfinite(c->rad_per_count) && c->rad_per_count > 0.0f && isfinite(c->r_wheel) &&
                  c->r_wheel > 0.0f;
    return gains && limits && scales;
}

bool balance_init(balance_t *b, const balance_config_t *cfg, float accel_angle, int32_t counts) {
    b->ok = false;
    /* Written so that a NaN angle fails the comparison. */
    if (!balance_config_ok(cfg) || !(fabsf(accel_angle) <= BALANCE_MAX_TILT_RAD)) {
        return false;
    }
    comp_filter_init(&b->tilt, cfg->tau_s, cfg->dt, accel_angle);
    speed_est_init(&b->wheel, cfg->speed_window, cfg->rad_per_count, cfg->dt, counts);
    b->speed = (pid_ctrl_t){.kp = cfg->speed_kp,
                            .ki = cfg->speed_ki,
                            .kd = 0.0f,
                            .i_limit = cfg->max_lean,
                            .out_min = -cfg->max_lean,
                            .out_max = cfg->max_lean};
    b->angle = (pid_ctrl_t){.kp = cfg->angle_kp,
                            .ki = cfg->angle_ki,
                            .kd = cfg->angle_kd,
                            .i_limit = cfg->v_max,
                            .out_min = -cfg->v_max,
                            .out_max = cfg->v_max};
    pid_ctrl_reset(&b->speed);
    pid_ctrl_reset(&b->angle);
    b->dt = cfg->dt;
    b->r_wheel = cfg->r_wheel;
    b->ground_speed = b->lean_ref = 0.0f;
    b->ok = true;
    return true;
}

void balance_fault(balance_t *b) {
    b->ok = false;
}

bool balance_step(balance_t *b, float gyro_rate, float accel_angle, int32_t counts, float speed_ref,
                  float *volts) {
    *volts = 0.0f;
    if (!b->ok) {
        return false;
    }
    b->ok = false; /* until every check below has passed */
    if (!isfinite(gyro_rate) || !isfinite(accel_angle) || !isfinite(speed_ref)) {
        return false;
    }
    float tilt = comp_filter_update(&b->tilt, gyro_rate, accel_angle);
    /* Wheel speed is relative to the body, so add the body's own rotation to get ground speed. */
    float speed = (speed_est_update(&b->wheel, counts) + gyro_rate) * b->r_wheel;
    b->ground_speed = speed;
    if (!(fabsf(tilt) <= BALANCE_MAX_TILT_RAD) || !(fabsf(speed) <= BALANCE_MAX_SPEED_M_S)) {
        return false;
    }
    /* Moving too fast forward: lean back. */
    float lean_ref = -pid_ctrl_update(&b->speed, speed - speed_ref, 0.0f, b->dt);
    b->lean_ref = lean_ref;
    float out = pid_ctrl_update(&b->angle, tilt - lean_ref, gyro_rate, b->dt);
    if (!isfinite(out)) {
        return false;
    }
    *volts = out;
    b->ok = true;
    return true;
}
