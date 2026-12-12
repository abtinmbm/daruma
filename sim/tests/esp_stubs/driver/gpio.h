/* Stand-in for ESP-IDF's driver/gpio.h: only what the host tests need. */
#pragma once
#include <stdint.h>
#define ESP_OK 0
#define ESP_FAIL (-1)
#define BIT(n) (1u << (n))
typedef int esp_err_t;
typedef enum { GPIO_PULLUP_ONLY, GPIO_PULLDOWN_ONLY, GPIO_FLOATING = 3 } gpio_pull_mode_t;
typedef enum { GPIO_MODE_OUTPUT = 2 } gpio_mode_t;
esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode);
esp_err_t gpio_set_level(int pin, uint32_t level);
esp_err_t gpio_set_direction(int pin, gpio_mode_t mode);
