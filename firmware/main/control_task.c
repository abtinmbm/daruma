#include "control_task.h"

#include "battery.h"
#include "driver/gpio.h"
#include "encoders.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "motors.h"

/* docs/wiring.md */
#define PIN_TIMING 21 /* high while a period is being worked on, for the logic analyzer */
#define PIN_BUTTON 14 /* to GND */

#define STACK_BYTES 4096
#define CORE 1

/* This task only. */
static robot_t robot;
static uint32_t battery_mv; /* last reading */
static uint32_t gain_answers;
static robot_gain_answer_t gain_answer;

static telemetry_ring_t ring;
static TaskHandle_t handle; /* for the task that called control_start only */

typedef struct {
    bool stop;
    bool set_gain;
    robot_gain_t gain;
    float value;
} request_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static control_status_t status; /* guarded by lock */
static request_t request;       /* guarded by lock */

static void publish(void) {
    control_status_t now = {
        .running = true,
        .on = robot.on,
        .reason = robot.reason,
        .events = robot.events,
        .battery_mv = battery_mv,
        .gyro_offset_known = robot.gyro.known,
        .gyro_offset = robot.gyro.offset,
        .wheels_apart = robot.wheels.largest,
        .gain_answers = gain_answers,
        .gain_answer = gain_answer,
    };
    for (int i = 0; i < ROBOT_GAINS; i++) {
        now.gains[i] = robot_gain(&robot, (robot_gain_t)i);
    }
    taskENTER_CRITICAL(&lock);
    status = now;
    taskEXIT_CRITICAL(&lock);
}

control_status_t control_status(void) {
    taskENTER_CRITICAL(&lock);
    const control_status_t now = status;
    taskEXIT_CRITICAL(&lock);
    return now;
}

void control_request_stop(void) {
    taskENTER_CRITICAL(&lock);
    request.stop = true;
    taskEXIT_CRITICAL(&lock);
}

void control_request_gain(robot_gain_t gain, float value) {
    taskENTER_CRITICAL(&lock);
    request.set_gain = true;
    request.gain = gain;
    request.value = value;
    taskEXIT_CRITICAL(&lock);
}

static request_t take_request(void) {
    taskENTER_CRITICAL(&lock);
    const request_t taken = request;
    request = (request_t){0};
    taskEXIT_CRITICAL(&lock);
    return taken;
}

bool control_next_record(telemetry_t *record) {
    return telemetry_get(&ring, record);
}

uint32_t control_lost_records(void) {
    return telemetry_lost(&ring);
}

uint32_t control_stack_left(void) {
    return control_status().running ? (uint32_t)uxTaskGetStackHighWaterMark(handle) : 0u;
}

static telemetry_t last_record;

/* ran: the motors were on when the period started, so the controller's own values are from this run. */
static void record(const robot_input_t *in, int64_t time_us, float volts, bool ran) {
    telemetry_t t = last_record; /* zeros would look like a robot standing still and upright */
    t.accel_old = false;
    t.missed = 1u;
    t.volts = 0.0f;
    if (!ran) {
        t.speed = t.lean_ref = 0.0f;
    }
    if (in->imu_ok) {
        t = (telemetry_t){0};
        t.accel_angle = t.tilt = comp_filter_accel_angle(in->imu.accel_fwd_g, in->imu.accel_up_g);
        t.gyro = in->imu.gyro_rad_s - robot.gyro.offset;
        t.left = in->left;
        t.right = in->right;
        t.accel_old = !in->imu.accel_new;
        t.missed = in->missed;
        t.volts = volts;
        if (ran) {
            t.tilt = robot.balance.tilt.angle;
            t.lean_ref = robot.balance.lean_ref;
            t.speed = robot.balance.ground_speed;
        }
    }
    t.time_us = time_us;
    t.on = robot.on;
    t.reason = (uint8_t)robot.reason;
    t.battery_mv = battery_mv;
    t.work_us = (uint32_t)(esp_timer_get_time() - time_us);
    last_record = t;
    telemetry_put(&ring, &t);
}

bool control_setup(void) {
    robot_init(&robot, &ROBOT_BALANCE_CONFIG);
    return gpio_set_level(PIN_TIMING, 0) == ESP_OK &&
           gpio_set_direction(PIN_TIMING, GPIO_MODE_OUTPUT) == ESP_OK &&
           gpio_set_direction(PIN_BUTTON, GPIO_MODE_INPUT) == ESP_OK &&
           gpio_set_pull_mode(PIN_BUTTON, GPIO_PULLUP_ONLY) == ESP_OK && imu_init();
}

void control_period(void) {
    robot_input_t in = {0};
    imu_sample_t sample;
    in.imu_ok = imu_wait(&sample);
    gpio_set_level(PIN_TIMING, 1);
    const int64_t time_us = in.imu_ok ? sample.time_us : esp_timer_get_time();
    const bool ran = robot.on;
    const request_t asked = take_request();
    in.stop = asked.stop;
    if (asked.set_gain) {
        gain_answer = robot_set_gain(&robot, asked.gain, asked.value);
        gain_answers++;
    }
    if (in.imu_ok) { /* if not, off first: nothing else is looked at */
        in.imu = sample.reading;
        in.missed = sample.missed;
        in.counts_ok = encoders_read(&in.left, &in.right);
        in.battery_mv = battery_mv = battery_read_mv();
        in.button = gpio_get_level(PIN_BUTTON) == 0;
    }
    float volts;
    bool ok = true;
    switch (robot_step(&robot, &in, &volts)) {
        case ROBOT_DRIVE:
            ok = motors_drive(volts, volts, (float)in.battery_mv / 1000.0f, sample.time_us);
            break;
        case ROBOT_ARM:
            /* This also clears a motors_off made by another task since the button was pressed. None makes
             * one. */
            motors_clear_fault();
            ok = motors_arm();
            break;
        case ROBOT_OFF:
            motors_off();
            break;
    }
    if (!ok) {
        volts = 0.0f;
        motors_off();
        robot_stop(&robot, ROBOT_MOTORS);
    }
    publish();
    record(&in, time_us, volts, ran);
    gpio_set_level(PIN_TIMING, 0);
}

static void control_task(void *arg) {
    (void)arg;
    if (!control_setup()) {
        motors_off();
        vTaskDelete(NULL); /* imu_wait would return at once, every time */
    }
    while (true) {
        control_period();
    }
}

void control_start(void) {
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    ESP_LOGI("control", "Static memory: stack %u, state %u, telemetry %u bytes", (unsigned)sizeof stack,
             (unsigned)sizeof robot, (unsigned)sizeof ring);
    handle = xTaskCreateStaticPinnedToCore(control_task, "control", STACK_BYTES, NULL,
                                           configMAX_PRIORITIES - 2, stack, &task, CORE);
}
