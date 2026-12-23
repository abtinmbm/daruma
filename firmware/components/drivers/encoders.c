#include "encoders.h"

#include <stddef.h>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

/* docs/wiring.md */
#define LEFT_A 4
#define LEFT_B 5
#define RIGHT_A 6
#define RIGHT_B 7

/* The motors face opposite ways, so wired the same they count opposite ways when the robot rolls forward.
 * Signs from turning each wheel by hand on the bench. A wrong sign makes the speed loop push the robot away
 * instead of holding it, so still roll the built robot forward by hand and check that both counts rise. */
#define LEFT_SIGN (-1)
#define RIGHT_SIGN 1

/* The hardware counter is 16-bit and restarts from 0 here; the PCNT driver adds up the restarts. About 7.6
 * wheel turns, so a 10-turn test at the bench goes through it. */
#define COUNT_LIMIT 10000

/* Shorter pulses are ignored as electrical noise. At the motor's top speed edges are about 140 us apart. */
#define GLITCH_NS 10000

static pcnt_unit_handle_t left_unit;
static pcnt_unit_handle_t right_unit;
static bool ready;

/* Counts edges of one signal, with the other giving the direction. */
static bool add_channel(pcnt_unit_handle_t unit, int edge_pin, int level_pin,
                        pcnt_channel_edge_action_t rising, pcnt_channel_edge_action_t falling) {
    const pcnt_chan_config_t config = {.edge_gpio_num = edge_pin, .level_gpio_num = level_pin};
    pcnt_channel_handle_t channel = NULL;
    return pcnt_new_channel(unit, &config, &channel) == ESP_OK &&
           pcnt_channel_set_edge_action(channel, rising, falling) == ESP_OK &&
           pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                         PCNT_CHANNEL_LEVEL_ACTION_INVERSE) == ESP_OK;
}

/* Counts every edge of both signals (4 per encoder pulse), upwards when A leads B. */
static bool start(int pin_a, int pin_b, pcnt_unit_handle_t *unit) {
    const pcnt_unit_config_t config = {
        .low_limit = -COUNT_LIMIT,
        .high_limit = COUNT_LIMIT,
        .flags.accum_count = true, /* needs both watch points below */
    };
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = GLITCH_NS};
    return pcnt_new_unit(&config, unit) == ESP_OK && pcnt_unit_set_glitch_filter(*unit, &filter) == ESP_OK &&
           add_channel(*unit, pin_a, pin_b, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                       PCNT_CHANNEL_EDGE_ACTION_INCREASE) &&
           add_channel(*unit, pin_b, pin_a, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                       PCNT_CHANNEL_EDGE_ACTION_DECREASE) &&
           /* So that an unplugged encoder reads as still, instead of picking up noise. */
           gpio_set_pull_mode(pin_a, GPIO_PULLUP_ONLY) == ESP_OK &&
           gpio_set_pull_mode(pin_b, GPIO_PULLUP_ONLY) == ESP_OK &&
           pcnt_unit_add_watch_point(*unit, -COUNT_LIMIT) == ESP_OK &&
           pcnt_unit_add_watch_point(*unit, COUNT_LIMIT) == ESP_OK && pcnt_unit_enable(*unit) == ESP_OK &&
           pcnt_unit_clear_count(*unit) == ESP_OK && pcnt_unit_start(*unit) == ESP_OK;
}

bool encoders_init(void) {
    if (!ready) {
        ready = start(LEFT_A, LEFT_B, &left_unit) && start(RIGHT_A, RIGHT_B, &right_unit);
    }
    return ready;
}

bool encoders_read(int32_t *left, int32_t *right) {
    int l;
    int r;
    if (!ready || pcnt_unit_get_count(left_unit, &l) != ESP_OK ||
        pcnt_unit_get_count(right_unit, &r) != ESP_OK) {
        return false;
    }
    *left = LEFT_SIGN * l;
    *right = RIGHT_SIGN * r;
    return true;
}
