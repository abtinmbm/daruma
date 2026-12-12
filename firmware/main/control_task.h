/*
 * The task that keeps the robot upright: once per IMU sample it reads the sensors, lets robot_step decide,
 * and commands the motors. Highest priority, on core 1.
 */
#ifndef DARUMA_CONTROL_TASK_H
#define DARUMA_CONTROL_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "robot.h"

typedef struct {
    bool running; /* false: the IMU couldn't be set up, so nothing runs */
    bool on;
    robot_reason_t reason;
    uint32_t events;
    uint32_t battery_mv;
    bool gyro_offset_known;
    float gyro_offset;     /* rad/s */
    uint32_t wheels_apart; /* largest difference in this or the last run, counts */
} control_status_t;

/* Starts the task. Call once, after motors_init, encoders_init and battery_init, and before anything sets up
 * GPIO interrupts (see imu_init). If one of those failed the task still runs, and refuses to arm. */
void control_start(void);

/* How it is doing, as of the last control period. From any task. */
control_status_t control_status(void);

/* The task's two parts, separate for the host tests. */
bool control_setup(void);
void control_period(void);

#endif /* DARUMA_CONTROL_TASK_H */
