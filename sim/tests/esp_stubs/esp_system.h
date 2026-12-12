/* Stand-in for ESP-IDF's esp_system.h. */
#pragma once
#include "driver/gpio.h"
esp_err_t esp_register_shutdown_handler(void (*handler)(void));
