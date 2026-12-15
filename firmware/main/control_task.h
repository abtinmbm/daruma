/*
 * The task that keeps the robot upright: once per IMU sample it reads the sensors, lets robot_step decide,
 * and commands the motors. Highest priority, on core 1.
 */
#ifndef DARUMA_CONTROL_TASK_H
#define DARUMA_CONTROL_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "robot.h"
#include "telemetry.h"

typedef struct {
    bool running; /* false: the IMU couldn't be set up, so nothing runs */
    bool on;
    robot_reason_t reason;
    uint32_t events;
    uint32_t battery_mv;
    bool gyro_offset_known;
    float gyro_offset;     /* rad/s */
    uint32_t wheels_apart; /* largest difference in this or the last run, counts */
    float gains[ROBOT_GAINS];
    uint32_t gain_answers; /* goes up when a control_request_gain has been dealt with */
    robot_gain_answer_t gain_answer;
} control_status_t;

/* Starts the task. Call once, after motors_init, encoders_init and battery_init, and before anything sets up
 * GPIO interrupts (see imu_init). If one of those failed the task still runs, and refuses to arm. */
void control_start(void);

/* How it is doing, as of the last control period. From any task. */
control_status_t control_status(void);

/* Both are dealt with in the next control period, and don't wait for it. For one task only. If the control
 * task isn't running nothing happens, and the motors are off anyway. */
void control_request_stop(void);
void control_request_gain(robot_gain_t gain, float value);

/* The next record of what it did. For one task only. False if there is nothing new. */
bool control_next_record(telemetry_t *record);

/* Records dropped because nobody took them in time. */
uint32_t control_lost_records(void);

/* Bytes of its stack that have never been used, or 0 if it doesn't run. */
uint32_t control_stack_left(void);

/* The task's two parts, separate for the host tests. */
bool control_setup(void);
void control_period(void);

#endif /* DARUMA_CONTROL_TASK_H */
