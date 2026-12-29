/*
 * Runs bench.c about 416 times a second on core 1, with the real drivers. It works without the IMU too, so
 * the drivers can be tested before the sensors.
 */
#ifndef DARUMA_BENCH_TASK_H
#define DARUMA_BENCH_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "bench.h"

typedef struct {
    bool imu_ready;
    uint32_t periods; /* since boot: stands still if the task doesn't run */
    bool on;
    bool ran;
    bench_program_t program;
    uint32_t step;
    bench_end_t end;
    uint32_t events;
    int32_t left_moved, right_moved;
    uint32_t lowest_mv;
    uint32_t wheels_apart;
    bool counts_ok;
    int32_t left, right;
    uint32_t battery_mv;
    bool button;
    uint32_t imu_failures; /* waits without a usable sample */
    uint32_t imu_count;    /* goes up with every new half second in imu */
    bench_imu_t imu;
} bench_status_t;

/* Call once, after the drivers are set up and before anything sets up GPIO interrupts. */
void bench_start(void);

bench_status_t bench_status(void);

/* Dealt with in the next period. For one task only. A stop wins. */
void bench_request_stop(void);
void bench_request(const bench_program_t *program);

/* A command was typed: from now on, until the next restart, the button can't start anything. */
void bench_laptop_used(void);

/* The task's two parts, separate for the host tests. */
void bench_setup(void);
void bench_period(void);

#endif /* DARUMA_BENCH_TASK_H */
