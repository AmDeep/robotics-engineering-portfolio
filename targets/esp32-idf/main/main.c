/*
 * ESP-IDF GPIO example. Configure the target and build with idf.py in an
 * ESP-IDF workspace; this source is not part of the host build.
 */
#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STATUS_LED_GPIO GPIO_NUM_2

void app_main(void) {
  const gpio_config_t config = {
      .pin_bit_mask = 1ULL << STATUS_LED_GPIO,
      .mode = GPIO_MODE_OUTPUT,
      .pull_up_en = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  ESP_ERROR_CHECK(gpio_config(&config));
#ifdef PORTFOLIO_HOST_TEST
  for (unsigned cycle = 0; cycle < 2U; ++cycle) {
#else
  for (;;) {
#endif
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_GPIO, 1));
    vTaskDelay(pdMS_TO_TICKS(500));
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_GPIO, 0));
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}
