#ifndef PORTFOLIO_TEST_FREERTOS_TASK_H
#define PORTFOLIO_TEST_FREERTOS_TASK_H

#include "FreeRTOS.h"
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t *last_wake, TickType_t increment);
void vTaskDelay(TickType_t ticks);
BaseType_t xTaskCreate(TaskFunction_t function, const char *name,
                       unsigned stack_words, void *argument,
                       unsigned priority, TaskHandle_t *handle);
void vTaskDelete(TaskHandle_t task);

#endif
