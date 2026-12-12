/* Stand-in for ESP-IDF's driver/spi_master.h: only what the host tests need (see fake_lsm6dsox.c). */
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"

typedef enum { SPI2_HOST = 1 } spi_host_device_t;
typedef enum { SPI_DMA_DISABLED } spi_dma_chan_t;
typedef struct spi_device_t *spi_device_handle_t;
typedef struct {
    int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num;
} spi_bus_config_t;
typedef struct {
    uint8_t mode;
    uint16_t cs_ena_pretrans;
    uint8_t cs_ena_posttrans;
    int clock_speed_hz, spics_io_num, queue_size;
} spi_device_interface_config_t;
typedef struct {
    size_t length; /* bits */
    const void *tx_buffer;
    void *rx_buffer;
} spi_transaction_t;

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *config, spi_dma_chan_t dma);
esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *config,
                             spi_device_handle_t *device);
esp_err_t spi_device_polling_transmit(spi_device_handle_t device, spi_transaction_t *transaction);
