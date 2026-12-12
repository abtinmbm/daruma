/* The battery pin's ADC as battery.c uses it. A calibrated reading is the raw one minus 20, to tell them apart. */
#include <stdbool.h>
#include <stddef.h>

#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

static int raw_value, calls, fail_call;
static bool unit_made, channel_set, curve_made;

/* Power-on state; the n-th ESP-IDF call from now on fails (0: none does). */
void fake_reset(int fail_at) {
    raw_value = 1000;
    calls = 0;
    fail_call = fail_at;
    unit_made = channel_set = curve_made = false;
}

void fake_raw(int raw) {
    raw_value = raw;
}

static esp_err_t result(bool ok) {
    return ++calls == fail_call || !ok ? ESP_FAIL : ESP_OK;
}

esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *unit) {
    *unit = NULL;
    unit_made = c->unit_id == ADC_UNIT_1; /* GPIO1 */
    return result(unit_made);
}

esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t unit, adc_channel_t channel,
                                     const adc_oneshot_chan_cfg_t *c) {
    (void)unit;
    channel_set = unit_made && channel == ADC_CHANNEL_0 && c->atten == ADC_ATTEN_DB_6 && c->bitwidth == ADC_BITWIDTH_12;
    return result(channel_set);
}

esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *handle) {
    *handle = NULL;
    /* Has to be for the same settings as the channel. */
    curve_made = c->unit_id == ADC_UNIT_1 && c->chan == ADC_CHANNEL_0 && c->atten == ADC_ATTEN_DB_6 &&
                 c->bitwidth == ADC_BITWIDTH_12;
    return result(curve_made);
}

esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t unit, adc_channel_t channel, int *raw) {
    (void)unit;
    esp_err_t r = result(channel_set && channel == ADC_CHANNEL_0);
    if (r == ESP_OK) {
        *raw = raw_value;
    }
    return r;
}

esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t handle, int raw, int *mv) {
    (void)handle;
    *mv = raw - 20;
    return result(curve_made);
}
