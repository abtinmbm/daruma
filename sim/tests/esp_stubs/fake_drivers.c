/* What control_task.c and the bench program talk to: the four drivers and the pins, each answering what the test last set. Every call that
 * matters is logged by a letter: t/T timing pin low/high, w imu_wait, e encoders, b battery, o motors off, c clear,
 * a arm, d drive. Like the real one, the motor driver refuses to arm while latched, and to drive while not armed, with
 * a sample that isn't newer than the last one and the arming, or 9 ms after the last command. The time is the one of
 * the current sample, and reading the clock gives 400 us more. */
#include <string.h>

#include "battery.h"
#include "driver/gpio.h"
#include "encoders.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "motors.h"

#define TIMING 21
#define BUTTON 14

typedef struct {
    bool imu_ok;
    float accel_fwd_g, accel_up_g, gyro_rad_s;
    uint32_t missed;
    int64_t time_us;
    bool counts_ok;
    int32_t left, right;
    uint32_t battery_mv;
    bool pressed;
} input_t;

#define WORK_US 400

static input_t next;
static char log_[32];
static float left_volts, right_volts, battery_volts;
static int64_t sample_us, last_us;
static int task_core, task_priority, task_stack;
static bool imu_works, armed, latched, refuse_arm, refuse_drive, button_input, pull_up, timing_output;

void fake_reset(bool imu) {
    next = (input_t){0};
    imu_works = imu;
    armed = refuse_arm = refuse_drive = button_input = pull_up = timing_output = false;
    latched = true;
    log_[0] = 0;
}

void fake_input(const input_t *in) {
    next = *in;
    log_[0] = 0;
}

void fake_refuse(bool arm, bool drive) {
    refuse_arm = arm;
    refuse_drive = drive;
}

const char *fake_calls(void) {
    return log_;
}

bool fake_armed(void) {
    return armed;
}

void fake_drive(float *left, float *right, float *battery, int64_t *us) {
    *left = left_volts;
    *right = right_volts;
    *battery = battery_volts;
    *us = sample_us;
}

void fake_task(int *core, int *priority, int *stack) {
    *core = task_core;
    *priority = task_priority;
    *stack = task_stack;
}

static void note(char c) {
    size_t n = strlen(log_);
    if (n + 1 < sizeof log_) {
        log_[n] = c;
        log_[n + 1] = 0;
    }
}

bool imu_init(void) {
    return imu_works;
}

bool imu_wait(imu_sample_t *out) {
    note('w');
    if (!next.imu_ok) {
        return false;
    }
    *out = (imu_sample_t){.reading = {next.accel_fwd_g, next.accel_up_g, next.gyro_rad_s, true},
                          .time_us = next.time_us,
                          .missed = next.missed};
    return true;
}

bool encoders_read(int32_t *left, int32_t *right) {
    note('e');
    if (next.counts_ok) {
        *left = next.left;
        *right = next.right;
    }
    return next.counts_ok;
}

uint32_t battery_read_mv(void) {
    note('b');
    return next.battery_mv;
}

void motors_off(void) {
    note('o');
    armed = false;
    latched = true;
}

void motors_clear_fault(void) {
    note('c');
    latched = false;
}

bool motors_arm(void) {
    note('a');
    armed = !latched && !armed && !refuse_arm;
    latched = !armed;
    last_us = next.time_us;
    return armed;
}

bool motors_drive(float left, float right, float v_battery, int64_t us) {
    note('d');
    left_volts = left;
    right_volts = right;
    battery_volts = v_battery;
    sample_us = us;
    armed = armed && !refuse_drive && us > last_us && us - last_us < 9000;
    last_us = us;
    latched = !armed;
    return armed;
}

esp_err_t gpio_set_level(int pin, uint32_t level) {
    if (pin == TIMING && timing_output) {
        note(level ? 'T' : 't');
    }
    return pin == TIMING ? ESP_OK : ESP_FAIL;
}

esp_err_t gpio_set_direction(int pin, gpio_mode_t mode) {
    timing_output = timing_output || (pin == TIMING && mode == GPIO_MODE_OUTPUT);
    button_input = button_input || (pin == BUTTON && mode == GPIO_MODE_INPUT);
    return ESP_OK;
}

esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode) {
    pull_up = pin == BUTTON && mode == GPIO_PULLUP_ONLY;
    return ESP_OK;
}

/* Without its pull-up the open button would read anything. */
int gpio_get_level(int pin) {
    return pin == BUTTON && button_input && pull_up ? !next.pressed : 0;
}

void fake_lock(portMUX_TYPE *lock) {
    (void)lock;
}

void fake_unlock(portMUX_TYPE *lock) {
    (void)lock;
}

TaskHandle_t xTaskCreateStaticPinnedToCore(void (*code)(void *), const char *name, uint32_t stack_bytes, void *arg,
                                           uint32_t priority, StackType_t *stack, StaticTask_t *task, BaseType_t core) {
    (void)code, (void)name, (void)arg, (void)stack, (void)task;
    task_core = core;
    task_priority = (int)priority;
    task_stack = (int)stack_bytes;
    return NULL;
}

void vTaskDelete(TaskHandle_t task) {
    (void)task;
}

void vTaskDelay(TickType_t ticks) {
    (void)ticks;
}

uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t task) {
    (void)task;
    return 1234;
}

int64_t esp_timer_get_time(void) {
    return next.time_us + WORK_US;
}
