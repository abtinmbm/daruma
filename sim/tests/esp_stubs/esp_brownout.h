/* Stand-in for ESP-IDF's esp_brownout.h. */
#pragma once
#include "driver/gpio.h"
esp_err_t esp_brownout_register_callback(void (*callback)(void));
