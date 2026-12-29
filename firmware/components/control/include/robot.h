/*
 * What the robot does in each control period: stay off, arm, or drive. Holds every reason to turn the motors
 * off except the ones motors.c has itself.
 *
 * Arming: hold the button for a second, then let go. The short press that stops a run can't start one.
 * After any stop the motors stay off until the next such press.
 *
 * Plain C99 with no ESP-IDF dependency, so the host tests can run it against the simulated robot.
 */
#ifndef DARUMA_ROBOT_H
#define DARUMA_ROBOT_H

#include <stdbool.h>
#include <stdint.h>

#include "balance.h"
#include "battery_check.h"
#include "gyro_offset.h"
#include "imu_regs.h"
#include "runaway_check.h"
#include "stall_check.h"
#include "wheel_check.h"

#define ROBOT_HOLD_PERIODS 416u /* button, 1 s at 416 Hz */
#define ROBOT_BOUNCE_PERIODS \
    12u /* 29 ms, longer than contacts bounce: a press stops, and letting go counts, after this */
#define ROBOT_ARM_TILT_RAD 0.1745329f /* 10 degrees, the largest start tested in simulation */

/* The gains and settings the simulation was tuned with. */
extern const balance_config_t ROBOT_BALANCE_CONFIG;

/* The gains that can be changed from the laptop. */
typedef enum {
    ROBOT_ANGLE_KP,
    ROBOT_ANGLE_KI,
    ROBOT_ANGLE_KD,
    ROBOT_SPEED_KP,
    ROBOT_SPEED_KI,
    ROBOT_GAINS /* how many there are */
} robot_gain_t;

extern const char *const ROBOT_GAIN_NAMES[ROBOT_GAINS];

typedef enum {
    ROBOT_GAIN_SET,
    ROBOT_GAIN_MOTORS_ON, /* refused: only while the motors are off */
    ROBOT_GAIN_BAD        /* refused: not a number the controller can use */
} robot_gain_answer_t;

/* Why the motors are off: what stopped the last run, or refused the last try to arm. */
typedef enum {
    ROBOT_NOT_ARMED_YET, /* also while running */
    ROBOT_BUTTON,
    ROBOT_IMU,    /* no sample in time, or one that can't be used */
    ROBOT_MISSED, /* a sample went by unused; the tilt filter needs every one */
    ROBOT_ENCODERS,
    ROBOT_BATTERY,
    ROBOT_WHEELS_APART,
    ROBOT_BALANCE, /* fell over, or an impossible speed or number */
    ROBOT_STALL,
    ROBOT_MOTORS,      /* refused by motors.c */
    ROBOT_NO_OFFSET,   /* can't arm: hasn't been at rest for a second yet */
    ROBOT_NOT_UPRIGHT, /* can't arm */
    ROBOT_LAPTOP,      /* stopped from the laptop */
    ROBOT_RUNAWAY      /* wheels fast for too long: off the ground? */
} robot_reason_t;

typedef struct {
    bool imu_ok; /* false: none of the rest is looked at */
    imu_reading_t imu;
    uint32_t missed; /* samples lost before this one */
    bool counts_ok;
    int32_t left, right;
    uint32_t battery_mv; /* 0 if it couldn't be read */
    bool button;         /* pressed */
    bool stop;           /* asked for from the laptop */
} robot_input_t;

typedef enum {
    ROBOT_OFF,  /* MOTORS OFF: all four driver inputs low */
    ROBOT_ARM,  /* clear the motor driver's latch and arm it; the first voltage comes next period */
    ROBOT_DRIVE /* both motors get *volts */
} robot_action_t;

typedef struct {
    balance_config_t config;
    balance_t balance;
    wheel_check_t wheels;
    stall_check_t stall;
    runaway_check_t runaway;
    battery_check_t battery;
    gyro_offset_t gyro;
    uint32_t pressed_for; /* periods */
    uint32_t released_for;
    bool ignore_press; /* until the button has been released */
    bool on;
    robot_reason_t reason;
    uint32_t events; /* goes up with every arming, stop and refusal */
} robot_t;

/* Off, with nothing measured yet. Call once at boot. */
void robot_init(robot_t *r, const balance_config_t *config);

/* One control period. *volts is 0 unless the answer is ROBOT_DRIVE. */
robot_action_t robot_step(robot_t *r, const robot_input_t *in, float *volts);

/* Takes effect at the next arming. The one place that decides when a gain may change. */
robot_gain_answer_t robot_set_gain(robot_t *r, robot_gain_t gain, float value);

float robot_gain(const robot_t *r, robot_gain_t gain);

/* The caller couldn't do what robot_step said. It must turn the motors off too. */
void robot_stop(robot_t *r, robot_reason_t reason);

#endif /* DARUMA_ROBOT_H */
