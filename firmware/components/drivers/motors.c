#include "motors.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_attr.h"
#include "esp_brownout.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "motor_pwm.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"

#define PWM_MODE LEDC_LOW_SPEED_MODE
#define PWM_TIMER LEDC_TIMER_0
#define PWM_BITS LEDC_TIMER_11_BIT /* the most the 80 MHz clock allows at 20 kHz */
#define PWM_HZ 20000
#define DUTY_MAX (1u << 11) /* input high for the whole period */

/* docs/wiring.md */
#define LEFT_IN1 15
#define LEFT_IN2 16
#define RIGHT_IN1 17
#define RIGHT_IN2 8

/* LEDC channel n drives PINS[n]. */
static const int PINS[] = {LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2};
#define N_PINS 4

/* The motors face opposite ways, so wired the same they need opposite voltages to roll the robot forward.
 * Expected, not tested yet: check one motor at a time at bring-up, wheels raised. */
#define LEFT_SIGN 1.0f
#define RIGHT_SIGN (-1.0f)

/* Motors off if this long passes without a motors_drive (the control period is 2.4 ms). */
#define WATCHDOG_US 10000

/* Level 4 trips at about 2.84 V, the default at about 2.44 V. Both are below the 3.0 V the chip is specified
 * for, so this is a last resort. An old local sdkconfig keeps the old level: delete it and build again. */
_Static_assert(CONFIG_ESP_BROWNOUT_DET_LVL == 4, "brownout level must be 4, see sdkconfig.defaults");

/* Guards the state below and every write to the PWM, so no task can switch a pin back on after another turned
 * it off. */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bool ready;
static bool armed;
static bool latched = true; /* off until motors_clear_fault */
static int64_t last_drive_us;

/* Takes the four pins away from the PWM and drives them low, with register writes only: no lock, no flash, so
 * it works in a crash. The motors then stay off until the next boot. */
static void IRAM_ATTR cut_pins(void) {
    const uint32_t mask = BIT(LEFT_IN1) | BIT(LEFT_IN2) | BIT(RIGHT_IN1) | BIT(RIGHT_IN2);
    REG_WRITE(GPIO_OUT_W1TC_REG, mask);
    REG_WRITE(GPIO_ENABLE_W1TS_REG, mask);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * LEFT_IN1, SIG_GPIO_OUT_IDX);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * LEFT_IN2, SIG_GPIO_OUT_IDX);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * RIGHT_IN1, SIG_GPIO_OUT_IDX);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * RIGHT_IN2, SIG_GPIO_OUT_IDX);
}

/* A crash restarts the CPUs but not the PWM, which would keep driving the motors until the next motors_init.
 */
void __real_esp_panic_handler(panic_info_t *info);
void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info) {
    cut_pins();
    __real_esp_panic_handler(info);
}

/* Call with the lock held. */
static void all_low(void) {
    armed = false;
    latched = true;
    if (!ready) {
        return; /* never armed: the pins are low already */
    }
    for (int n = 0; n < N_PINS; n++) {
        (void)ledc_stop(PWM_MODE, (ledc_channel_t)n, 0);
    }
}

/* The PWM needs no CPU, so without this a stalled control task would leave the last voltage on. */
static void check_alive(void *arg) {
    (void)arg;
    taskENTER_CRITICAL(&lock);
    if (armed && esp_timer_get_time() - last_drive_us > WATCHDOG_US) {
        all_low();
    }
    taskEXIT_CRITICAL(&lock);
}

/* Call with the lock held. */
static bool set_duty(int n, uint32_t duty) {
    return ledc_set_duty(PWM_MODE, (ledc_channel_t)n, duty) == ESP_OK &&
           ledc_update_duty(PWM_MODE, (ledc_channel_t)n) == ESP_OK;
}

/* Call with the lock held. */
static bool write_both(motor_pwm_t left, motor_pwm_t right) {
    return set_duty(0, left.in1) && set_duty(1, left.in2) && set_duty(2, right.in1) && set_duty(3, right.in2);
}

bool motors_init(void) {
    if (ready) {
        return true;
    }
    bool ok = true;
    for (int n = 0; n < N_PINS; n++) {
        /* Level before direction, so the pin never drives high. */
        ok = gpio_set_level(PINS[n], 0) == ESP_OK && ok;
        ok = gpio_set_direction(PINS[n], GPIO_MODE_OUTPUT) == ESP_OK && ok;
    }
    const ledc_timer_config_t timer = {
        .speed_mode = PWM_MODE,
        .duty_resolution = PWM_BITS,
        .timer_num = PWM_TIMER,
        .freq_hz = PWM_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    ok = ok && ledc_timer_config(&timer) == ESP_OK;
    for (int n = 0; ok && n < N_PINS; n++) {
        const ledc_channel_config_t channel = {
            .gpio_num = PINS[n],
            .speed_mode = PWM_MODE,
            .channel = (ledc_channel_t)n,
            .timer_sel = PWM_TIMER,
            .duty = 0, /* on all four at once, this is low */
            .hpoint = 0,
        };
        ok = ledc_channel_config(&channel) == ESP_OK;
    }
    const esp_timer_create_args_t watchdog = {.callback = check_alive, .name = "motors"};
    esp_timer_handle_t timer_handle = NULL;
    ok = ok && esp_timer_create(&watchdog, &timer_handle) == ESP_OK &&
         esp_timer_start_periodic(timer_handle, WATCHDOG_US / 2) == ESP_OK &&
         esp_register_shutdown_handler(cut_pins) == ESP_OK &&
         /* A supply dip resets the chip without going through the crash or shutdown handlers. */
         esp_brownout_register_callback(cut_pins) == ESP_OK;
    taskENTER_CRITICAL(&lock);
    ready = ok;
    all_low();
    taskEXIT_CRITICAL(&lock);
    return ok;
}

void motors_off(void) {
    taskENTER_CRITICAL(&lock);
    all_low();
    taskEXIT_CRITICAL(&lock);
}

void motors_clear_fault(void) {
    taskENTER_CRITICAL(&lock);
    latched = false;
    taskEXIT_CRITICAL(&lock);
}

bool motors_arm(void) {
    const motor_pwm_t brake = {.in1 = DUTY_MAX, .in2 = DUTY_MAX};
    taskENTER_CRITICAL(&lock);
    armed = ready && !latched && write_both(brake, brake);
    last_drive_us = esp_timer_get_time();
    if (!armed) {
        all_low();
    }
    bool ok = armed;
    taskEXIT_CRITICAL(&lock);
    return ok;
}

bool motors_drive(float left_volts, float right_volts, float v_battery) {
    motor_pwm_t left;
    motor_pwm_t right;
    bool ok = motor_pwm_from_volts(LEFT_SIGN * left_volts, v_battery, DUTY_MAX, &left) &&
              motor_pwm_from_volts(RIGHT_SIGN * right_volts, v_battery, DUTY_MAX, &right);
    taskENTER_CRITICAL(&lock);
    ok = ok && armed && write_both(left, right);
    if (ok) {
        last_drive_us = esp_timer_get_time();
    } else {
        all_low();
    }
    taskEXIT_CRITICAL(&lock);
    return ok;
}
