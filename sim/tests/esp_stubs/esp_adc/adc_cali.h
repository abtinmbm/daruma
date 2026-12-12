/* Stand-in for ESP-IDF's esp_adc/adc_cali.h. */
#pragma once
#include "driver/gpio.h"

typedef struct adc_cali *adc_cali_handle_t;
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t handle, int raw, int *mv);
