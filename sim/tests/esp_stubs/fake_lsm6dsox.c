/* An LSM6DSOX on SPI, as far as imu.c uses it, with the interrupt, the task notification and a fake clock.
 *
 * It produces a sample every 2404 us once the gyro is on, and the interrupt only if INT1 is set to pulse on gyro
 * data. The accelerometer's value can follow a little later than the gyro's, and a transfer takes its real time, so
 * a value can change in the middle of one. A setting only counts if it was written to the register the datasheet gives. */
#include <stdbool.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PERIOD_US 2404
#define INT1 9

static uint8_t regs[128];
static uint8_t out[12]; /* the next sample's gyro and accelerometer bytes */
static int64_t now, next_sample, accel_at;
static int accel_lag;
static bool noise;
static void (*handler)(void *);
static uint32_t pending;
static int calls, fail_call, wire, stuck_reg, old_accel, pin_type, pin_pull, lock_depth;
static bool interrupt_on;

/* Power-on state; the n-th ESP-IDF call from now on fails (0: none does). */
void fake_reset(int fail_at) {
    memset(regs, 0, sizeof regs);
    memset(out, 0, sizeof out);
    regs[0x0F] = 0x6C;
    regs[0x12] = 0x04;
    regs[0x18] = 0xE0;
    now = 1000000;
    next_sample = accel_at = 0;
    accel_lag = 0;
    noise = false;
    handler = NULL;
    pending = 0;
    calls = old_accel = pin_type = lock_depth = 0;
    fail_call = fail_at;
    wire = stuck_reg = pin_pull = -1;
    interrupt_on = true;
}

static esp_err_t result(void) {
    return ++calls == fail_call ? ESP_FAIL : ESP_OK;
}

static void sample(void) {
    regs[0x1E] |= 0x02;
    memcpy(&regs[0x22], out, 6);
    accel_at = now + accel_lag;
    bool pulse = regs[0x0B] == 0x80 && regs[0x0D] == 0x02;
    if (interrupt_on && pulse && handler && pin_type == GPIO_INTR_POSEDGE) {
        handler(NULL);
    }
}

static void accel_sample(void) {
    if (old_accel > 0) {
        old_accel--;
        return;
    }
    regs[0x1E] |= 0x01;
    memcpy(&regs[0x28], &out[6], 6);
    out[6] ^= noise; /* the last bit of x */
}

void fake_advance(int64_t us) {
    for (int64_t end = now + us; now < end;) {
        now++;
        bool on = regs[0x11] >> 4 == 6; /* 416 Hz */
        if (!on) {
            next_sample = now + PERIOD_US;
        } else if (now >= next_sample) {
            next_sample += PERIOD_US;
            sample();
        }
        if (now == accel_at) {
            accel_sample();
        }
    }
}

int64_t fake_now(void) {
    return now;
}

void fake_set_sample(const uint8_t *bytes) {
    memcpy(out, bytes, sizeof out);
}

void fake_set_reg(int reg, int value) {
    regs[reg] = (uint8_t)value;
}

int fake_reg(int reg) {
    return regs[reg];
}

/* MISO stuck at this byte; -1: working. */
void fake_wire(int level) {
    wire = level;
}

/* Writes to this register are lost. */
void fake_stuck_reg(int reg) {
    stuck_reg = reg;
}

/* The next n samples come without a new accelerometer value. */
void fake_old_accel(int n) {
    old_accel = n;
}

/* The accelerometer's new value comes this long after the gyro's, with a little noise on it. */
void fake_accel_lag(int us) {
    accel_lag = us;
    noise = true;
}

void fake_interrupt(bool on) {
    interrupt_on = on;
}

int fake_pull(void) {
    return pin_pull;
}

/* --- what imu.c calls --- */

void fake_lock(portMUX_TYPE *lock) {
    (void)lock;
    lock_depth++;
}

void fake_unlock(portMUX_TYPE *lock) {
    (void)lock;
    lock_depth--;
}

int64_t esp_timer_get_time(void) {
    return now;
}

void vTaskDelay(TickType_t ticks) {
    fake_advance((int64_t)ticks * 1000);
}

TaskHandle_t xTaskGetCurrentTaskHandle(void) {
    return (TaskHandle_t)regs; /* any value but NULL */
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken) {
    pending += task == (TaskHandle_t)regs;
    *woken = pdTRUE;
}

uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks) {
    for (int64_t end = now + (int64_t)ticks * 1000; pending == 0 && now < end;) {
        fake_advance(1);
    }
    uint32_t n = pending;
    pending = clear ? 0 : n - (n > 0);
    return n;
}

esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *c, spi_dma_chan_t dma) {
    bool ok = host == SPI2_HOST && dma == SPI_DMA_DISABLED && c->sclk_io_num == 12 && c->mosi_io_num == 11 &&
              c->miso_io_num == 13 && c->quadwp_io_num == -1 && c->quadhd_io_num == -1; /* docs/wiring.md */
    return ok ? result() : ESP_FAIL;
}

esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *c,
                             spi_device_handle_t *device) {
    (void)host;
    *device = NULL;
    bool mode = c->mode == 0 || c->mode == 3;
    return mode && c->clock_speed_hz <= 10000000 && c->spics_io_num == 10 ? result() : ESP_FAIL;
}

static void write_reg(int reg, uint8_t value) {
    if (reg == stuck_reg) {
        return;
    }
    if (reg == 0x12 && (value & 1)) { /* software reset: all settings back to their defaults */
        memset(regs, 0, sizeof regs);
        regs[0x0F] = 0x6C;
        regs[0x18] = 0xE0;
        value = 0x04;
    }
    regs[reg] = value;
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t device, spi_transaction_t *t) {
    (void)device;
    const uint8_t *tx = t->tx_buffer;
    uint8_t *rx = t->rx_buffer;
    int reg = tx[0] & 0x7F;
    size_t n = t->length / 8;
    rx[0] = 0xA5; /* junk during the address byte */
    const int byte_us = 2; /* at 4 MHz */
    fake_advance(byte_us);
    for (size_t i = 1; i < n; i++, reg++) {
        rx[i] = wire >= 0 ? (uint8_t)wire : tx[0] & 0x80 ? regs[reg] : 0xA5;
        if (!(tx[0] & 0x80)) {
            write_reg(reg, tx[i]);
        } else if (reg >= 0x22 && reg < 0x2E) {
            regs[0x1E] &= reg < 0x28 ? ~0x02 : ~0x01; /* read: no longer new */
        }
        if (!(regs[0x12] & 0x04)) {
            reg--; /* register address doesn't move on by itself */
        }
        fake_advance(byte_us);
    }
    return result();
}

esp_err_t gpio_set_direction(int pin, gpio_mode_t mode) {
    return pin == INT1 && mode == GPIO_MODE_INPUT ? result() : ESP_FAIL;
}

esp_err_t gpio_set_pull_mode(int pin, gpio_pull_mode_t mode) {
    pin_pull = pin == INT1 ? (int)mode : -1;
    return result();
}

esp_err_t gpio_set_intr_type(int pin, gpio_int_type_t type) {
    pin_type = pin == INT1 ? (int)type : 0;
    return result();
}

esp_err_t gpio_install_isr_service(int flags) {
    (void)flags;
    return result();
}

esp_err_t gpio_isr_handler_add(int pin, void (*h)(void *), void *arg) {
    (void)arg;
    if (result() != ESP_OK || pin != INT1) {
        return ESP_FAIL;
    }
    handler = h;
    return ESP_OK;
}
