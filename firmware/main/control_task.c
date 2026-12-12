#include "control_task.h"

#include "battery.h"
#include "driver/gpio.h"
#include "encoders.h"
#include "esp_log.h"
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

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static control_status_t status; /* guarded by lock */

static void publish(void) {
    const control_status_t now = {
        .running = true,
        .on = robot.on,
        .reason = robot.reason,
        .events = robot.events,
        .battery_mv = battery_mv,
        .gyro_offset_known = robot.gyro.known,
        .gyro_offset = robot.gyro.offset,
        .wheels_apart = robot.wheels.largest,
    };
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
        motors_off();
        robot_stop(&robot, ROBOT_MOTORS);
    }
    publish();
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
    ESP_LOGI("control", "Static memory: stack %u, state %u bytes", (unsigned)sizeof stack,
             (unsigned)sizeof robot);
    xTaskCreateStaticPinnedToCore(control_task, "control", STACK_BYTES, NULL, configMAX_PRIORITIES - 2, stack,
                                  &task, CORE);
}
