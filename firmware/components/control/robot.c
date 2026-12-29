#include "robot.h"

#include <math.h>
#include <string.h>

const balance_config_t ROBOT_BALANCE_CONFIG = {
    .angle_kp = 100.0f,
    .angle_ki = 380.0f,
    .angle_kd = 5.3f,
    .speed_kp = 0.41f,
    .speed_ki = 0.13f,
    .max_lean = 0.25f,
    .v_max = 9.6f,
    .tau_s = 0.55f,
    .dt = 1.0f / 416.0f,
    .rad_per_count = (float)(6.283185307179586 / 1320.0 / 2.0), /* half, for left + right */
    .r_wheel = 0.033495f,
    .speed_window = 8u,
};

const char *const ROBOT_GAIN_NAMES[ROBOT_GAINS] = {
    [ROBOT_ANGLE_KP] = "angle_kp", [ROBOT_ANGLE_KI] = "angle_ki", [ROBOT_ANGLE_KD] = "angle_kd",
    [ROBOT_SPEED_KP] = "speed_kp", [ROBOT_SPEED_KI] = "speed_ki",
};

/* NULL if there is no such gain. */
static float *find_gain(balance_config_t *c, robot_gain_t gain) {
    switch (gain) {
        case ROBOT_ANGLE_KP:
            return &c->angle_kp;
        case ROBOT_ANGLE_KI:
            return &c->angle_ki;
        case ROBOT_ANGLE_KD:
            return &c->angle_kd;
        case ROBOT_SPEED_KP:
            return &c->speed_kp;
        case ROBOT_SPEED_KI:
            return &c->speed_ki;
        case ROBOT_GAINS:
            break;
    }
    return NULL;
}

robot_gain_answer_t robot_set_gain(robot_t *r, robot_gain_t gain, float value) {
    if (r->on) {
        return ROBOT_GAIN_MOTORS_ON;
    }
    balance_config_t changed = r->config;
    float *place = find_gain(&changed, gain);
    if (place == NULL) {
        return ROBOT_GAIN_BAD;
    }
    *place = value;
    if (!balance_config_ok(&changed)) {
        return ROBOT_GAIN_BAD;
    }
    r->config = changed;
    return ROBOT_GAIN_SET;
}

float robot_gain(const robot_t *r, robot_gain_t gain) {
    balance_config_t config = r->config;
    const float *place = find_gain(&config, gain);
    return place == NULL ? 0.0f : *place;
}

void robot_init(robot_t *r, const balance_config_t *config) {
    memset(r, 0, sizeof *r);
    r->config = *config;
    r->ignore_press = true; /* a button stuck down from the start never arms */
    r->reason = ROBOT_NOT_ARMED_YET;
}

void robot_stop(robot_t *r, robot_reason_t reason) {
    if (r->on || r->reason != reason) {
        r->events++;
    }
    r->on = false;
    r->reason = reason;
    r->pressed_for = 0u;
    r->ignore_press = true;
    r->gyro.periods = 0u; /* its second at rest has to be in one piece */
    balance_fault(&r->balance);
}

static robot_action_t off(robot_t *r, robot_reason_t reason) {
    robot_stop(r, reason);
    return ROBOT_OFF;
}

/* True once, when the button has been let go after being held long enough to arm. */
static bool released_after_hold(robot_t *r, bool pressed) {
    if (pressed) {
        r->released_for = 0u;
        r->pressed_for += r->ignore_press ? 0u : 1u;
        return false;
    }
    if (++r->released_for < ROBOT_BOUNCE_PERIODS) {
        return false; /* maybe only a bouncing contact, with the finger still on it */
    }
    r->released_for = ROBOT_BOUNCE_PERIODS;
    bool held = r->pressed_for >= ROBOT_HOLD_PERIODS;
    r->pressed_for = 0u;
    r->ignore_press = false;
    return held;
}

/* Adding keeps the half counts that averaging would round off. */
static int32_t both(const robot_input_t *in) {
    return (int32_t)((uint32_t)in->left + (uint32_t)in->right);
}

/* ROBOT_NOT_ARMED_YET: nothing, go ahead. */
static robot_reason_t what_prevents_arming(robot_t *r, const robot_input_t *in, float accel_angle) {
    if (!in->counts_ok) {
        return ROBOT_ENCODERS;
    }
    if (!battery_check_may_arm(&r->battery)) {
        return ROBOT_BATTERY;
    }
    if (!r->gyro.known) {
        return ROBOT_NO_OFFSET;
    }
    if (!(fabsf(accel_angle) <= ROBOT_ARM_TILT_RAD)) {
        return ROBOT_NOT_UPRIGHT;
    }
    return balance_init(&r->balance, &r->config, accel_angle, both(in)) ? ROBOT_NOT_ARMED_YET : ROBOT_BALANCE;
}

static robot_action_t arm(robot_t *r, const robot_input_t *in, float accel_angle) {
    r->events++;
    r->reason = what_prevents_arming(r, in, accel_angle);
    if (r->reason != ROBOT_NOT_ARMED_YET) {
        return ROBOT_OFF;
    }
    wheel_check_init(&r->wheels, in->left, in->right);
    stall_check_init(&r->stall);
    runaway_check_init(&r->runaway);
    r->on = true;
    return ROBOT_ARM;
}

robot_action_t robot_step(robot_t *r, const robot_input_t *in, float *volts) {
    *volts = 0.0f;
    if (!in->imu_ok) {
        return off(r, ROBOT_IMU);
    }
    battery_check_add(&r->battery, in->battery_mv);
    bool arm_now = released_after_hold(r, in->button);
    if (in->stop) {
        /* If it's off already, only end a press that was about to arm, and keep the reason. */
        return off(r, r->on ? ROBOT_LAPTOP : r->reason);
    }
    float accel_angle = comp_filter_accel_angle(in->imu.accel_fwd_g, in->imu.accel_up_g);
    if (!r->on) {
        if (in->button || in->missed > 0u) {
            r->gyro.periods = 0u; /* with a hand on it, it isn't at rest */
        } else {
            gyro_offset_add(&r->gyro, in->imu.gyro_rad_s);
        }
        return arm_now ? arm(r, in, accel_angle) : ROBOT_OFF;
    }
    if (r->pressed_for >= ROBOT_BOUNCE_PERIODS) {
        return off(r, ROBOT_BUTTON);
    }
    if (in->missed > 0u) {
        return off(r, ROBOT_MISSED);
    }
    if (!in->counts_ok) {
        return off(r, ROBOT_ENCODERS);
    }
    if (!battery_check_may_run(&r->battery)) {
        return off(r, ROBOT_BATTERY);
    }
    if (!wheel_check_step(&r->wheels, in->left, in->right)) {
        return off(r, ROBOT_WHEELS_APART);
    }
    float out;
    if (!balance_step(&r->balance, in->imu.gyro_rad_s - r->gyro.offset, accel_angle, both(in), 0.0f, &out)) {
        return off(r, ROBOT_BALANCE);
    }
    if (!stall_check_step(&r->stall, out, in->left, in->right)) {
        return off(r, ROBOT_STALL);
    }
    if (!runaway_check_step(&r->runaway, r->balance.ground_speed)) {
        return off(r, ROBOT_RUNAWAY);
    }
    *volts = out;
    return ROBOT_DRIVE;
}
