#ifndef PORTFOLIO_TEST_FREERTOS_QUEUE_H
#define PORTFOLIO_TEST_FREERTOS_QUEUE_H

#include "FreeRTOS.h"
QueueHandle_t xQueueCreate(unsigned length, unsigned item_size);
BaseType_t xQueueSendToBack(QueueHandle_t queue, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait);
void vQueueDelete(QueueHandle_t queue);

#endif
