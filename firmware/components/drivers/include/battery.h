/*
 * The pack voltage, through the divider on GPIO1. Wiring: docs/wiring.md.
 */
#ifndef DARUMA_BATTERY_H
#define DARUMA_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

/* Call once at boot. Returns false if the ADC, or the factory calibration stored in the chip, can't be used;
 * battery_read_mv then always returns 0. */
bool battery_init(void);

/* Measures now and returns the voltage of the + block in mV, or 0 if that failed. A sense wire that came off
 * also gives about 0. Waits for the conversion with interrupts off on this core: for the control task, right
 * after a sample. */
uint32_t battery_read_mv(void);

#endif /* DARUMA_BATTERY_H */
