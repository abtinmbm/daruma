#include "battery.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

/* docs/wiring.md: GPIO1, 1.05 V with a full pack. 6 dB reads up to 1.6 V accurately. */
#define CHANNEL ADC_CHANNEL_0
#define ATTEN ADC_ATTEN_DB_6

/* Pack volts per volt at the pin: (100 + 10) / 10 kOhm. ESTIMATE, the resistors are 5 % parts: replace it at
 * bring-up with the ratio measured with the multimeter. */
#define DIVIDER 11.0f

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t calibration;
static bool ready;

static bool read_pin(int *mv) {
    int raw;
    return adc_oneshot_read(adc, CHANNEL, &raw) == ESP_OK &&
           adc_cali_raw_to_voltage(calibration, raw, mv) == ESP_OK;
}

bool battery_init(void) {
    if (ready) {
        return true;
    }
    const adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    const adc_oneshot_chan_cfg_t channel = {.atten = ATTEN, .bitwidth = ADC_BITWIDTH_12};
    const adc_cali_curve_fitting_config_t curve = {
        .unit_id = ADC_UNIT_1, .chan = CHANNEL, .atten = ATTEN, .bitwidth = ADC_BITWIDTH_12};
    int mv;
    /* ESP-IDF creates the ADC's lock, allocating memory, on the first read: do that here, not in the control
     * loop. */
    ready = adc_oneshot_new_unit(&unit, &adc) == ESP_OK &&
            adc_oneshot_config_channel(adc, CHANNEL, &channel) == ESP_OK &&
            adc_cali_create_scheme_curve_fitting(&curve, &calibration) == ESP_OK && read_pin(&mv);
    return ready;
}

uint32_t battery_read_mv(void) {
    int mv;
    if (!ready || !read_pin(&mv) || mv < 0) {
        return 0;
    }
    return (uint32_t)((float)mv * DIVIDER + 0.5f);
}
