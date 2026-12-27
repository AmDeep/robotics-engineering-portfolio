#ifndef PORTFOLIO_TEST_FREERTOS_KERNEL_H
#define PORTFOLIO_TEST_FREERTOS_KERNEL_H

#include <stddef.h>
#include <stdint.h>
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef void (*TaskFunction_t)(void *);
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(milliseconds) (milliseconds)

#endif
