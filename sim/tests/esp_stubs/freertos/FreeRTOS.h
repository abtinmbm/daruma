/* Host stand-in for FreeRTOS.h, so the firmware compiles in the host test suite. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdFALSE 0
#define configTICK_RATE_HZ 1000
#define configMAX_PRIORITIES 25
typedef uint8_t StackType_t;
typedef struct {
    int unused;
} StaticTask_t;
#define pdTRUE 1
#define portYIELD_FROM_ISR(woken) ((void)(woken))
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
void fake_lock(portMUX_TYPE *lock);
void fake_unlock(portMUX_TYPE *lock);
#define portENTER_CRITICAL(lock) fake_lock(lock)
#define portEXIT_CRITICAL(lock) fake_unlock(lock)
#define portENTER_CRITICAL_ISR(lock) fake_lock(lock)
#define portEXIT_CRITICAL_ISR(lock) fake_unlock(lock)
#define taskENTER_CRITICAL(lock) fake_lock(lock)
#define taskEXIT_CRITICAL(lock) fake_unlock(lock)
