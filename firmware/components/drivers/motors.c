#include "motors.h"

#include <stddef.h>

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
/* All below 32, so one register write reaches all four at once. */
#define PIN_MASK (BIT(LEFT_IN1) | BIT(LEFT_IN2) | BIT(RIGHT_IN1) | BIT(RIGHT_IN2))

/* The motors face opposite ways, so wired the same they need opposite voltages to roll the robot forward.
 * Signs from the voltage each motor makes when turned by hand; still check one at a time at bring-up. */
#define LEFT_SIGN (-1.0f)
#define RIGHT_SIGN 1.0f

/* Motors off 10 ms after the last motors_drive (the control period is 2.4 ms): a command this late is
 * refused, and the watchdog looks every WATCHDOG_TICK_US. */
#define DRIVE_GAP_US 9000
#define WATCHDOG_TICK_US 1000

/* Oldest IMU sample a command may come from: about two control periods. */
#define SAMPLE_AGE_US 5000

/* The PWM loads new duties at the start of its next 50 us period. Twice that, to be sure. */
#define PWM_LOAD_US 100

/* Level 4 trips at about 2.84 V, the default at about 2.44 V. Both are below the 3.0 V the chip is specified
 * for, so this is a last resort. An old local sdkconfig keeps the old level: delete it and build again. */
_Static_assert(CONFIG_ESP_BROWNOUT_DET_LVL == 4, "brownout level must be 4, see sdkconfig.defaults");

/* Guards the state below and every write to the PWM, so no task can switch a pin back on after another turned
 * it off. */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bool ready;
static bool armed;
static bool latched = true; /* off until motors_clear_fault */
static int64_t armed_us;
static int64_t last_drive_us;
static int64_t last_sample_us;

/* Takes the four pins away from the PWM and drives them low, with register writes only: no lock, no flash, so
 * it works in a crash. The motors then stay off until the next boot. */
static void IRAM_ATTR cut_pins(void) {
    REG_WRITE(GPIO_ENABLE_W1TC_REG, PIN_MASK); /* all four off at once, before taking them one by one */
    REG_WRITE(GPIO_OUT_W1TC_REG, PIN_MASK);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * LEFT_IN1, SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * LEFT_IN2, SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * RIGHT_IN1, SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL);
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * RIGHT_IN2, SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL);
    REG_WRITE(GPIO_ENABLE_W1TS_REG, PIN_MASK);
}

/* A crash restarts the CPUs but not the PWM, which would keep driving the motors until the next motors_init.
 */
void __real_esp_panic_handler(panic_info_t *info);
void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info) {
    cut_pins();
    __real_esp_panic_handler(info);
}

/* Switches off the four pin outputs in one write, and the pull-downs take the driver inputs low. Stopping the
 * PWM channels instead would take one at a time, each at its next period: with one input low and the other
 * still high, the motor gets a pulse of full drive. The PWM keeps running, unseen. Call with the lock held.
 */
static void all_low(void) {
    armed = false;
    latched = true;
    if (!ready) {
        return; /* never armed: the pins are low already */
    }
    REG_WRITE(GPIO_ENABLE_W1TC_REG, PIN_MASK);
}

/* esp_restart runs this in an ordinary task while the others still run, so it takes the lock and disarms
 * first: a motors_drive halfway through the cut would switch the pins back on. */
static void on_restart(void) {
    taskENTER_CRITICAL(&lock);
    all_low();
    cut_pins();
    taskEXIT_CRITICAL(&lock);
}

/* The PWM needs no CPU, so without this a stalled control task would leave the last voltage on. */
static void check_alive(void *arg) {
    (void)arg;
    taskENTER_CRITICAL(&lock);
    if (armed && esp_timer_get_time() - last_drive_us >= DRIVE_GAP_US) {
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
        ok = gpio_set_pull_mode(PINS[n], GPIO_PULLDOWN_ONLY) == ESP_OK && ok; /* helps the fitted resistor */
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
    if (ok) {
        /* From here on GPIO_ENABLE decides whether the PWM reaches the pins. Off until the first drive. */
        REG_WRITE(GPIO_ENABLE_W1TC_REG, PIN_MASK);
        for (int n = 0; n < N_PINS; n++) {
            REG_SET_BIT(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * PINS[n], GPIO_FUNC0_OEN_SEL);
        }
    }
    const esp_timer_create_args_t watchdog = {.callback = check_alive, .name = "motors"};
    esp_timer_handle_t timer_handle = NULL;
    ok = ok && esp_timer_create(&watchdog, &timer_handle) == ESP_OK &&
         esp_timer_start_periodic(timer_handle, WATCHDOG_TICK_US) == ESP_OK &&
         esp_register_shutdown_handler(on_restart) == ESP_OK &&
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
    /* Only loads the brake; the pins stay off until the first motors_drive. */
    armed = ready && !latched && !armed && write_both(brake, brake);
    armed_us = last_drive_us = last_sample_us = esp_timer_get_time();
    if (!armed) {
        all_low();
    }
    bool ok = armed;
    taskEXIT_CRITICAL(&lock);
    return ok;
}

bool motors_drive(float left_volts, float right_volts, float v_battery, int64_t sample_us) {
    motor_pwm_t left;
    motor_pwm_t right;
    bool ok = motor_pwm_from_volts(LEFT_SIGN * left_volts, v_battery, DUTY_MAX, &left) &&
              motor_pwm_from_volts(RIGHT_SIGN * right_volts, v_battery, DUTY_MAX, &right);
    taskENTER_CRITICAL(&lock);
    /* Read the clock with the lock held: this task may have waited, or been stopped, since the sample. */
    const int64_t now = esp_timer_get_time();
    ok = ok && armed && now - last_drive_us < DRIVE_GAP_US && sample_us > last_sample_us &&
         sample_us <= now && now - sample_us <= SAMPLE_AGE_US && write_both(left, right);
    if (ok) {
        last_drive_us = now;
        last_sample_us = sample_us;
        if (now - armed_us >= PWM_LOAD_US) { /* else the brake may not be loaded yet: wait for the next one */
            REG_WRITE(GPIO_ENABLE_W1TS_REG, PIN_MASK);
        }
    } else {
        all_low();
    }
    taskEXIT_CRITICAL(&lock);
    return ok;
}
