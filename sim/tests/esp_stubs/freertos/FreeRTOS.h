/* Host stand-in for FreeRTOS.h, so the firmware compiles in the host test suite. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
void fake_lock(portMUX_TYPE *lock);
void fake_unlock(portMUX_TYPE *lock);
#define taskENTER_CRITICAL(lock) fake_lock(lock)
#define taskEXIT_CRITICAL(lock) fake_unlock(lock)
