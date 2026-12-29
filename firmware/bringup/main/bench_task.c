#include "bench_task.h"

#include <stddef.h>

#include "battery.h"
#include "driver/gpio.h"
#include "encoders.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "motors.h"

#define PIN_BUTTON 14 /* docs/wiring.md: to GND */

#define STACK_BYTES 4096
#define CORE 1

/* This task only. */
static bench_t bench;
static bench_imu_t imu_now, imu_last;
static uint32_t periods, imu_failures, imu_count;
static bool imu_ready;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bench_status_t status; /* these five guarded by lock */
static bool stop_asked, start_asked, laptop_used;
static bench_program_t program_asked;

bench_status_t bench_status(void) {
    taskENTER_CRITICAL(&lock);
    const bench_status_t now = status;
    taskEXIT_CRITICAL(&lock);
    return now;
}

void bench_request_stop(void) {
    taskENTER_CRITICAL(&lock);
    stop_asked = true;
    taskEXIT_CRITICAL(&lock);
}

void bench_request(const bench_program_t *program) {
    taskENTER_CRITICAL(&lock);
    start_asked = true;
    program_asked = *program;
    taskEXIT_CRITICAL(&lock);
}

void bench_laptop_used(void) {
    taskENTER_CRITICAL(&lock);
    laptop_used = true;
    taskEXIT_CRITICAL(&lock);
}

static void publish(const bench_input_t *in) {
    const bench_status_t now = {
        .imu_ready = imu_ready,
        .periods = ++periods,
        .on = bench.on,
        .ran = bench.ran,
        .program = bench.program,
        .step = bench.step,
        .end = bench.end,
        .events = bench.events,
        .left_moved = bench.left_moved,
        .right_moved = bench.right_moved,
        .lowest_mv = bench.lowest_mv,
        .wheels_apart = bench.wheels.largest,
        .counts_ok = in->counts_ok,
        .left = in->left,
        .right = in->right,
        .battery_mv = in->battery_mv,
        .button = in->button,
        .imu_failures = imu_failures,
        .imu_count = imu_count,
        .imu = imu_last,
    };
    taskENTER_CRITICAL(&lock);
    status = now;
    taskEXIT_CRITICAL(&lock);
}

void bench_setup(void) {
    bench_init(&bench);
    taskENTER_CRITICAL(&lock);
    laptop_used = false;
    taskEXIT_CRITICAL(&lock);
    imu_now = (bench_imu_t){0};
    gpio_set_direction(PIN_BUTTON, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_BUTTON, GPIO_PULLUP_ONLY);
    imu_ready = imu_init();
}

/* The IMU only sets the pace here. Without it a wait of 2 ms does. */
static void wait_for_sample(void) {
    imu_sample_t sample;
    if (!imu_ready) {
        vTaskDelay(pdMS_TO_TICKS(2));
    } else if (!imu_wait(&sample)) {
        imu_failures++;
    } else if (bench_imu_add(&imu_now, &sample.reading, sample.missed, sample.time_us, &imu_last)) {
        imu_count++;
    }
}

void bench_period(void) {
    wait_for_sample();
    bench_input_t in = {0};
    bench_program_t program;
    taskENTER_CRITICAL(&lock);
    in.stop = stop_asked;
    in.laptop = laptop_used;
    in.start = start_asked ? &program : NULL;
    program = program_asked;
    stop_asked = start_asked = false;
    taskEXIT_CRITICAL(&lock);
    in.counts_ok = encoders_read(&in.left, &in.right);
    in.battery_mv = battery_read_mv();
    in.button = gpio_get_level(PIN_BUTTON) == 0;
    in.now_us = esp_timer_get_time();

    float left;
    float right;
    bool ok = true;
    switch (bench_step(&bench, &in, &left, &right)) {
        case BENCH_DRIVE:
            /* These commands don't come from a sample, so the time they were worked out stands in for it. */
            ok = motors_drive(left, right, (float)in.battery_mv / 1000.0f, in.now_us);
            break;
        case BENCH_ARM:
            motors_clear_fault();
            ok = motors_arm();
            break;
        case BENCH_OFF:
            motors_off();
            break;
    }
    if (!ok) {
        motors_off();
        bench_stop(&bench, BENCH_MOTORS);
    }
    publish(&in);
}

static void bench_task(void *arg) {
    (void)arg;
    bench_setup();
    while (true) {
        bench_period();
    }
}

void bench_start(void) {
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    xTaskCreateStaticPinnedToCore(bench_task, "bench", STACK_BYTES, NULL, configMAX_PRIORITIES - 2, stack,
                                  &task, CORE);
}
