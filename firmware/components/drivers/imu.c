#include "imu.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* docs/wiring.md */
#define PIN_SCK 12
#define PIN_MOSI 11
#define PIN_MISO 13
#define PIN_CS 10
#define PIN_INT1 9

/* The sensor allows 10 MHz; slower because it's on jumper wires. One sample is 17 bytes: 34 us. */
#define SPI_HZ 4000000

/* Registers (LSM6DSOX datasheet, rev 4, section 9). */
#define READ 0x80
#define WHO_AM_I 0x0F
#define WHO_AM_I_VALUE 0x6C
#define CTRL3_C 0x12
#define CTRL3_C_SW_RESET 0x01

/* Sensors on last, with everything else in place. */
static const struct {
    uint8_t reg, value;
} SETTINGS[] = {
    {0x18, 0xE2},    /* CTRL9_XL: I3C off, rest default */
    {0x13, 0x04},    /* CTRL4_C: I2C off */
    {CTRL3_C, 0x44}, /* a value's two bytes always belong together; reads move on to the next register */
    {0x0B, 0x80},    /* COUNTER_BDR_REG1: a 75 us pulse per sample. A level would stay high after one missed
                      * read, and never wake the task again */
    {0x0D, 0x02},    /* INT1_CTRL: gyro sample ready on INT1 */
    {0x10, 0x68},    /* CTRL1_XL: 416 Hz, +-4 g */
    {0x11, 0x6C},    /* CTRL2_G: 416 Hz, +-2000 deg/s */
};
#define N_SETTINGS (sizeof SETTINGS / sizeof SETTINGS[0])

#define POWER_UP_MS 35
#define RESET_TRIES 10
#define GYRO_START_MS 100 /* 70 ms, and 3 samples to throw away */

#define TIMEOUT_MS 5
_Static_assert(configTICK_RATE_HZ == 1000, "TIMEOUT_MS needs a 1 ms tick");

/* Samples in a row without a new accelerometer value: it has stopped. */
#define MAX_OLD_ACCEL 4

static spi_device_handle_t sensor;
static TaskHandle_t task;
static bool ready;
static uint32_t old_accel;
static uint8_t last_accel[6];

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t sample_us; /* guarded by lock: two words, written by the interrupt */

static void IRAM_ATTR on_sample(void *arg) {
    (void)arg;
    BaseType_t woken = pdFALSE;
    portENTER_CRITICAL_ISR(&lock);
    sample_us = esp_timer_get_time();
    portEXIT_CRITICAL_ISR(&lock);
    vTaskNotifyGiveFromISR(task, &woken);
    portYIELD_FROM_ISR(woken);
}

/* One transfer: the register address, then len bytes in both directions. */
static bool transfer(uint8_t address, const uint8_t *out, uint8_t *in, size_t len) {
    /* Whole words, because the driver copies whole words. */
    static WORD_ALIGNED_ATTR uint8_t tx[20];
    static WORD_ALIGNED_ATTR uint8_t rx[20];
    _Static_assert(1 + IMU_REGS_LEN <= sizeof tx, "buffer too small");
    tx[0] = address;
    for (size_t i = 0; i < len; i++) {
        tx[1 + i] = out ? out[i] : 0;
    }
    spi_transaction_t t = {.length = 8 * (1 + len), .tx_buffer = tx, .rx_buffer = rx};
    if (spi_device_polling_transmit(sensor, &t) != ESP_OK) {
        return false;
    }
    for (size_t i = 0; in && i < len; i++) {
        in[i] = rx[1 + i];
    }
    return true;
}

static bool write_reg(uint8_t reg, uint8_t value) {
    return transfer(reg, &value, NULL, 1);
}

static bool reg_is(uint8_t reg, uint8_t value) {
    uint8_t got;
    return transfer(READ | reg, NULL, &got, 1) && got == value;
}

/* A restart of the ESP32 doesn't restart the sensor, so it may still be set up from before. */
static bool reset_sensor(void) {
    if (!write_reg(CTRL3_C, CTRL3_C_SW_RESET)) {
        return false;
    }
    for (int i = 0; i < RESET_TRIES; i++) {
        vTaskDelay(pdMS_TO_TICKS(2));
        if (reg_is(CTRL3_C, 0x04)) { /* the default */
            return true;
        }
    }
    return false;
}

static bool set_up_sensor(void) {
    vTaskDelay(pdMS_TO_TICKS(POWER_UP_MS));
    if (!reg_is(WHO_AM_I, WHO_AM_I_VALUE) || !reset_sensor()) {
        return false;
    }
    for (size_t i = 0; i < N_SETTINGS; i++) {
        if (!write_reg(SETTINGS[i].reg, SETTINGS[i].value)) {
            return false;
        }
    }
    for (size_t i = 0; i < N_SETTINGS; i++) {
        if (!reg_is(SETTINGS[i].reg, SETTINGS[i].value)) {
            return false;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(GYRO_START_MS));
    return true;
}

bool imu_init(void) {
    if (ready) {
        return true;
    }
    const spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    const spi_device_interface_config_t device = {
        .mode = 3,
        .clock_speed_hz = SPI_HZ,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .cs_ena_pretrans = 1, /* select the sensor a clock before the first edge, and one after the last */
        .cs_ena_posttrans = 1,
    };
    task = xTaskGetCurrentTaskHandle();
    /* Without DMA the driver never allocates memory during a transfer. */
    ready = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED) == ESP_OK &&
            spi_bus_add_device(SPI2_HOST, &device, &sensor) == ESP_OK &&
            /* Reads low, not random, if the wire comes off. */
            gpio_set_direction(PIN_INT1, GPIO_MODE_INPUT) == ESP_OK &&
            gpio_set_pull_mode(PIN_INT1, GPIO_PULLDOWN_ONLY) == ESP_OK && set_up_sensor() &&
            gpio_set_intr_type(PIN_INT1, GPIO_INTR_POSEDGE) == ESP_OK &&
            gpio_install_isr_service(0) == ESP_OK &&
            gpio_isr_handler_add(PIN_INT1, on_sample, NULL) == ESP_OK;
    return ready;
}

bool imu_wait(imu_sample_t *out) {
    if (!ready) {
        return false;
    }
    imu_sample_t s = {0};
    uint8_t regs[IMU_REGS_LEN];
    uint32_t samples = 0;
    /* If a sample came in during the last read, that read already took it and its wake-up is still waiting
     * here with nothing new to read. Then the next one counts. */
    for (int tries = 0; tries < 2; tries++) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(TIMEOUT_MS));
        if (n == 0) {
            return false;
        }
        samples += n;
        /* Before the read: if a sample comes in during it, the time is too old rather than too new. */
        portENTER_CRITICAL(&lock);
        s.time_us = sample_us;
        portEXIT_CRITICAL(&lock);
        if (!transfer(READ | IMU_REGS_START, NULL, regs, sizeof regs)) {
            return false;
        }
        if (imu_regs_new_gyro(regs)) {
            break;
        }
    }
    if (!imu_regs_decode(regs, &s.reading)) {
        return false;
    }
    /* The accelerometer can update between reading the status and reading its value. The status then says
     * old, now and on every sample after it, so look for a change in the value too: its noise changes it. */
    const uint8_t *accel = regs + IMU_REGS_ACCEL;
    s.reading.accel_new = s.reading.accel_new || memcmp(accel, last_accel, sizeof last_accel) != 0;
    memcpy(last_accel, accel, sizeof last_accel);
    old_accel = s.reading.accel_new ? 0 : old_accel + 1;
    if (old_accel >= MAX_OLD_ACCEL) {
        return false;
    }
    s.missed = samples - 1;
    *out = s;
    return true;
}
