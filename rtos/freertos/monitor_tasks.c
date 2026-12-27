/*
 * FreeRTOS integration example. Board-specific sensor_read() and
 * monitor_update() implementations are intentionally supplied by the board
 * project that includes this file.
 */
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t timestamp_ms;
  int32_t temperature_millidegrees;
  int32_t encoder_ticks;
} telemetry_sample_t;

extern bool sensor_read(telemetry_sample_t *sample);
extern void monitor_update(const telemetry_sample_t *sample);

static QueueHandle_t sample_queue;
static SemaphoreHandle_t monitor_mutex;
static TaskHandle_t sampler_handle;
static TaskHandle_t monitor_handle;
static uint32_t dropped_samples;

static void sampler_task(void *argument) {
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    telemetry_sample_t sample;
    if (sensor_read(&sample)) {
      if (xQueueSendToBack(sample_queue, &sample, 0) != pdPASS)
        ++dropped_samples;
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
  }
}

static void monitor_task(void *argument) {
  (void)argument;
  telemetry_sample_t sample;
  for (;;) {
    if (xQueueReceive(sample_queue, &sample, portMAX_DELAY) == pdPASS) {
      if (xSemaphoreTake(monitor_mutex, pdMS_TO_TICKS(20)) == pdPASS) {
        monitor_update(&sample);
        (void)xSemaphoreGive(monitor_mutex);
      }
    }
  }
}

bool portfolio_start_freertos_monitor(void) {
  sample_queue = xQueueCreate(16, sizeof(telemetry_sample_t));
  if (sample_queue == NULL) return false;
  monitor_mutex = xSemaphoreCreateMutex();
  if (monitor_mutex == NULL) {
    vQueueDelete(sample_queue);
    sample_queue = NULL;
    return false;
  }
  if (xTaskCreate(sampler_task, "sensor", 512, NULL, 3, &sampler_handle) !=
      pdPASS) {
    vSemaphoreDelete(monitor_mutex);
    vQueueDelete(sample_queue);
    monitor_mutex = NULL;
    sample_queue = NULL;
    return false;
  }
  if (xTaskCreate(monitor_task, "monitor", 768, NULL, 2, &monitor_handle) !=
      pdPASS) {
    vTaskDelete(sampler_handle);
    vSemaphoreDelete(monitor_mutex);
    vQueueDelete(sample_queue);
    sampler_handle = NULL;
    monitor_mutex = NULL;
    sample_queue = NULL;
    return false;
  }
  return true;
}
