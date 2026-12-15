/* Host stand-in for ESP-IDF's driver/uart.h: what link.c uses. */
#pragma once
#include <stdint.h>

#include "driver/gpio.h"

typedef int uart_port_t;
#define UART_NUM_0 0
esp_err_t uart_driver_install(uart_port_t port, int receive_bytes, int send_bytes, int queue_size, void *queue, int flags);
int uart_read_bytes(uart_port_t port, void *buffer, uint32_t length, uint32_t ticks);
