/* Stand-in for ESP-IDF's driver/gpio.h: only what the host tests need. */
#pragma once
#define ESP_OK 0
#define ESP_FAIL (-1)
typedef int esp_err_t;
typedef enum { GPIO_PULLUP_ONLY, GPIO_FLOATING = 3 } gpio_pull_mode_t;
esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode);
