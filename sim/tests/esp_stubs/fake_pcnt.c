/* A pulse counter that behaves like the ESP32-S3's as ESP-IDF v6.1 drives it: the hardware count restarts from 0
 * at a limit, and the restart is added up only with accum_count set and a watch point on that limit. */
#include <stdbool.h>
#include <string.h>

#include "driver/pulse_cnt.h"

struct pcnt_chan_t {
    pcnt_chan_config_t pins;
    pcnt_channel_edge_action_t pos, neg;
    pcnt_channel_level_action_t high, low;
};
struct pcnt_unit_t {
    pcnt_unit_config_t config;
    struct pcnt_chan_t chans[2];
    int n_chans, count, accum;
    bool watch_high, watch_low, enabled, started;
};

static struct pcnt_unit_t units[4];
static int n_units, calls, fail_call;
static int levels[49];

/* Forgets all units; the n-th driver call from now on fails (0: none does). */
void fake_reset(int fail_at) {
    memset(units, 0, sizeof units);
    memset(levels, 0, sizeof levels);
    n_units = calls = 0;
    fail_call = fail_at;
}

static esp_err_t result(void) {
    return ++calls == fail_call ? ESP_FAIL : ESP_OK;
}

void fake_set_pin(int pin, int level) {
    if (levels[pin] == level) {
        return;
    }
    levels[pin] = level;
    for (int i = 0; i < n_units; i++) {
        struct pcnt_unit_t *u = &units[i];
        for (int k = 0; u->started && k < u->n_chans; k++) {
            const struct pcnt_chan_t *c = &u->chans[k];
            if (c->pins.edge_gpio_num != pin) {
                continue;
            }
            pcnt_channel_edge_action_t edge = level ? c->pos : c->neg;
            pcnt_channel_level_action_t mode = levels[c->pins.level_gpio_num] ? c->high : c->low;
            int step = edge == PCNT_CHANNEL_EDGE_ACTION_INCREASE ? 1 : edge == PCNT_CHANNEL_EDGE_ACTION_DECREASE ? -1 : 0;
            step *= mode == PCNT_CHANNEL_LEVEL_ACTION_KEEP ? 1 : mode == PCNT_CHANNEL_LEVEL_ACTION_INVERSE ? -1 : 0;
            u->count += step;
            bool at_high = u->count >= u->config.high_limit;
            if (at_high || u->count <= u->config.low_limit) {
                if (u->config.flags.accum_count && (at_high ? u->watch_high : u->watch_low)) {
                    u->accum += u->count;
                }
                u->count = 0;
            }
        }
    }
}

esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode) {
    (void)pin;
    (void)mode;
    return result();
}

esp_err_t pcnt_new_unit(const pcnt_unit_config_t *config, pcnt_unit_handle_t *unit) {
    if (n_units >= 4 || config->high_limit > 32767 || config->low_limit < -32768) {
        return ESP_FAIL;
    }
    *unit = &units[n_units++];
    (*unit)->config = *config;
    return result();
}

esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t unit, const pcnt_glitch_filter_config_t *config) {
    /* 80 MHz clock, 10-bit threshold. */
    return unit->enabled || config->max_glitch_ns * 80 / 1000 > 1023 ? ESP_FAIL : result();
}

esp_err_t pcnt_new_channel(pcnt_unit_handle_t unit, const pcnt_chan_config_t *config, pcnt_channel_handle_t *chan) {
    if (unit->enabled || unit->n_chans >= 2) {
        return ESP_FAIL;
    }
    *chan = &unit->chans[unit->n_chans++];
    (*chan)->pins = *config;
    return result();
}

esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t chan, pcnt_channel_edge_action_t pos,
                                       pcnt_channel_edge_action_t neg) {
    chan->pos = pos;
    chan->neg = neg;
    return result();
}

esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t chan, pcnt_channel_level_action_t high,
                                        pcnt_channel_level_action_t low) {
    chan->high = high;
    chan->low = low;
    return result();
}

esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t unit, int value) {
    unit->watch_high |= value == unit->config.high_limit;
    unit->watch_low |= value == unit->config.low_limit;
    return result();
}

esp_err_t pcnt_unit_enable(pcnt_unit_handle_t unit) {
    unit->enabled = true;
    return result();
}

esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t unit) {
    unit->count = unit->accum = 0;
    return result();
}

esp_err_t pcnt_unit_start(pcnt_unit_handle_t unit) {
    unit->started = unit->enabled;
    return unit->enabled ? result() : ESP_FAIL;
}

esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t unit, int *value) {
    *value = unit->count + unit->accum;
    return result();
}
