/* Stand-in for the ESP32-S3's GPIO registers: the real offsets, sent to fake_motor_pins.c. */
#pragma once
#include <stdint.h>
#define GPIO_OUT_W1TS_REG 0x08
#define GPIO_OUT_W1TC_REG 0x0C
#define GPIO_ENABLE_W1TS_REG 0x24
#define GPIO_ENABLE_W1TC_REG 0x28
#define GPIO_FUNC0_OUT_SEL_CFG_REG 0x554
#define GPIO_FUNC0_OEN_SEL (1u << 10)
void fake_reg_write(uint32_t reg, uint32_t value);
uint32_t fake_reg_read(uint32_t reg);
#define REG_WRITE(reg, value) fake_reg_write((reg), (value))
#define REG_SET_BIT(reg, bits) fake_reg_write((reg), fake_reg_read(reg) | (bits))
