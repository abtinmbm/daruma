/* Host stand-in for freertos/task.h, only so firmware/main compiles in the host test suite. */
#pragma once
#include "freertos/FreeRTOS.h"
void vTaskDelay(TickType_t ticks);
typedef struct task *TaskHandle_t;
TaskHandle_t xTaskGetCurrentTaskHandle(void);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks);
TaskHandle_t xTaskCreateStaticPinnedToCore(void (*code)(void *), const char *name, uint32_t stack_bytes, void *arg,
                                           uint32_t priority, StackType_t *stack, StaticTask_t *task, BaseType_t core);
void vTaskDelete(TaskHandle_t task);
uint32_t uxTaskGetStackHighWaterMark(TaskHandle_t task);
