/* The ESP32-S3 parts motors.c uses, on a fake clock: GPIO output registers, PWM (LEDC), esp_timer and the lock.
 *
 * Like the real PWM, each channel loads a new duty or a stop only when the next 50 us period starts, so four
 * channels changed one after another can load in different periods. Every hardware access is a "step", and
 * fake_new_period_at makes a period start right before a chosen one,
 * and fake_before_step runs another task or core there. Every state of the four pins is logged.
 *
 * A pin's state is the time it is high per period: 0 (low) to 2048 (high). A pin that isn't driven is low
 * (pull-down resistor). Changes are instant here; on the robot a released pin takes the pull-down's time. */
#include <stdbool.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_brownout.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"

#define PERIOD_US 50
#define HIGH 2048
#define N_PINS 49
#define LOG_LEN 4096

static const int MOTOR_PINS[4] = {15, 16, 17, 8};

typedef struct {
    uint32_t duty, idle;
    bool on;
} channel_t;
static channel_t set[8], loaded[8];
static bool update[8];

static uint32_t out, enable, out_sel[N_PINS];
static int pull[N_PINS];
static int64_t now, timer_next;
static uint64_t timer_period;
static void (*timer_callback)(void *);
static void (*shutdown_handler)(void);
static void (*brownout_callback)(void);
static void (*before_lock)(void);
static void (*before_step)(void);
static int action_step, unlocked_writes;
static bool timer_stalled;
static int lock_depth, calls, fail_call, steps, period_step;
static int panics;
static uint32_t log_[LOG_LEN][4];
static int n_log;

static uint32_t pin_state(int pin) {
    bool enabled = enable >> pin & 1;
    uint32_t signal = out_sel[pin] & 0x1FF;
    if (signal == SIG_GPIO_OUT_IDX) {
        return enabled && (out >> pin & 1) ? HIGH : 0;
    }
    if ((out_sel[pin] & GPIO_FUNC0_OEN_SEL) && !enabled) {
        return 0;
    }
    const channel_t *c = &loaded[signal - LEDC_LS_SIG_OUT0_IDX];
    return c->on ? c->duty : c->idle * HIGH;
}

static void log_pins(void) {
    uint32_t s[4];
    for (int i = 0; i < 4; i++) {
        s[i] = pin_state(MOTOR_PINS[i]);
    }
    if (n_log < LOG_LEN && (n_log == 0 || memcmp(log_[n_log - 1], s, sizeof s) != 0)) {
        memcpy(log_[n_log++], s, sizeof s);
    }
}

static void new_period(void) {
    for (int n = 0; n < 8; n++) {
        if (update[n]) {
            loaded[n] = set[n];
            update[n] = false;
        }
    }
    log_pins();
}

static void step(void) {
    ++steps;
    if (steps == period_step) {
        new_period();
    }
    if (steps == action_step) {
        action_step = 0;
        before_step();
    }
}

/* A write that can make a pin go high. */
static void risky_write(void) {
    unlocked_writes += lock_depth == 0;
}

static esp_err_t result(void) {
    return ++calls == fail_call ? ESP_FAIL : ESP_OK;
}

/* --- for the tests --- */

/* Power-on state; the n-th ESP-IDF call from now on fails (0: none does). */
void fake_reset(int fail_at) {
    memset(set, 0, sizeof set);
    memset(loaded, 0, sizeof loaded);
    memset(update, 0, sizeof update);
    out = enable = 0;
    for (int i = 0; i < N_PINS; i++) {
        out_sel[i] = SIG_GPIO_OUT_IDX;
        pull[i] = -1;
    }
    now = 1000000;
    timer_next = 0;
    timer_period = 0;
    timer_callback = NULL;
    shutdown_handler = brownout_callback = NULL;
    before_lock = before_step = NULL;
    action_step = unlocked_writes = 0;
    timer_stalled = false;
    lock_depth = calls = steps = period_step = panics = 0;
    fail_call = fail_at;
    n_log = 0;
}

void fake_fail_at(int n) {
    calls = 0;
    fail_call = n;
}

/* A PWM period starts right before the n-th hardware access from now on (0: none). */
void fake_new_period_at(int n) {
    steps = 0;
    period_step = n;
}

/* Runs once, right before the n-th hardware access from now on. Only for code that may really run there: with the
 * lock held, that excludes anything that takes it. */
void fake_before_step(int n, void (*action)(void)) {
    steps = 0;
    action_step = n;
    before_step = action;
}

/* Since the last call: writes that can make a pin go high, made without the lock. */
int fake_unlocked_writes(void) {
    int n = unlocked_writes;
    unlocked_writes = 0;
    return n;
}

int fake_steps(void) {
    return steps;
}

void fake_stall_timer(bool stalled) {
    timer_stalled = stalled;
}

/* Runs once, just before the lock is next taken: another task getting in first. */
void fake_before_lock(void (*action)(void)) {
    before_lock = action;
}

void fake_advance(int64_t us) {
    for (int64_t end = now + us; now < end;) {
        now++;
        if (now % PERIOD_US == 0) {
            new_period();
        }
        if (timer_period && now >= timer_next) {
            timer_next += (int64_t)timer_period;
            if (!timer_stalled) {
                timer_callback(NULL);
            }
        }
    }
}

int64_t fake_now(void) {
    return now;
}

void fake_log_restart(void) {
    n_log = 0;
    log_pins();
}

int fake_log_size(void) {
    return n_log;
}

uint32_t fake_log_at(int i, int pin) {
    return log_[i][pin];
}

int fake_pull(int i) {
    return pull[MOTOR_PINS[i]];
}

int fake_lock_depth(void) {
    return lock_depth;
}

int fake_panics(void) {
    return panics;
}

void fake_restart(void) {
    shutdown_handler();
}

void fake_brownout(void) {
    brownout_callback();
}

/* --- what motors.c calls --- */

void fake_lock(portMUX_TYPE *lock) {
    (void)lock;
    void (*action)(void) = before_lock;
    before_lock = NULL;
    if (action) {
        action();
    }
    lock_depth++;
}

void fake_unlock(portMUX_TYPE *lock) {
    (void)lock;
    lock_depth--;
}

void fake_reg_write(uint32_t reg, uint32_t value) {
    step();
    if (reg == GPIO_OUT_W1TS_REG) {
        out |= value;
    } else if (reg == GPIO_OUT_W1TC_REG) {
        out &= ~value;
    } else if (reg == GPIO_ENABLE_W1TS_REG) {
        risky_write();
        enable |= value;
    } else if (reg == GPIO_ENABLE_W1TC_REG) {
        enable &= ~value;
    } else {
        out_sel[(reg - GPIO_FUNC0_OUT_SEL_CFG_REG) / 4] = value;
    }
    log_pins();
}

uint32_t fake_reg_read(uint32_t reg) {
    return out_sel[(reg - GPIO_FUNC0_OUT_SEL_CFG_REG) / 4];
}

esp_err_t gpio_set_level(int pin, uint32_t level) {
    fake_reg_write(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, BIT(pin));
    return result();
}

esp_err_t gpio_set_direction(int pin, gpio_mode_t mode) {
    (void)mode;
    out_sel[pin] = SIG_GPIO_OUT_IDX;
    fake_reg_write(GPIO_ENABLE_W1TS_REG, BIT(pin));
    return result();
}

esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode) {
    pull[pin] = (int)mode;
    return result();
}

esp_err_t ledc_timer_config(const ledc_timer_config_t *config) {
    return config->freq_hz * PERIOD_US == 1000000 && 1u << config->duty_resolution == HIGH ? result() : ESP_FAIL;
}

esp_err_t ledc_channel_config(const ledc_channel_config_t *config) {
    step();
    set[config->channel] = loaded[config->channel] = (channel_t){.duty = config->duty, .on = true};
    out_sel[config->gpio_num] = LEDC_LS_SIG_OUT0_IDX + (uint32_t)config->channel; /* the PWM enables the output */
    log_pins();
    return result();
}

esp_err_t ledc_set_duty(ledc_mode_t mode, ledc_channel_t channel, uint32_t duty) {
    (void)mode;
    step();
    risky_write();
    set[channel].duty = duty;
    return result();
}

esp_err_t ledc_update_duty(ledc_mode_t mode, ledc_channel_t channel) {
    (void)mode;
    step();
    risky_write();
    set[channel].on = true;
    update[channel] = true;
    return result();
}

esp_err_t ledc_stop(ledc_mode_t mode, ledc_channel_t channel, uint32_t idle_level) {
    (void)mode;
    step();
    set[channel].on = false;
    set[channel].idle = idle_level;
    update[channel] = true;
    return result();
}

int64_t esp_timer_get_time(void) {
    return now;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
    timer_callback = args->callback;
    *timer = NULL;
    return result();
}

esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us) {
    (void)timer;
    timer_period = period_us;
    timer_next = now + (int64_t)period_us;
    return result();
}

esp_err_t esp_register_shutdown_handler(void (*handler)(void)) {
    shutdown_handler = handler;
    return result();
}

esp_err_t esp_brownout_register_callback(void (*callback)(void)) {
    brownout_callback = callback;
    return result();
}

void __real_esp_panic_handler(panic_info_t *info) {
    (void)info;
    panics++;
}
