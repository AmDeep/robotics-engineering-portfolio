#include <assert.h>
#include <stddef.h>

static unsigned gpio_config_calls;
static unsigned gpio_levels[4];
static unsigned gpio_level_count;
static unsigned delays;

#include "driver/gpio.h"
#include "freertos/task.h"

int gpio_config(const gpio_config_t *config) {
  assert(config != NULL);
  assert(config->pin_bit_mask == (1ULL << GPIO_NUM_2));
  assert(config->mode == GPIO_MODE_OUTPUT);
  ++gpio_config_calls;
  return 0;
}

int gpio_set_level(gpio_num_t gpio, unsigned level) {
  assert(gpio == GPIO_NUM_2);
  assert(gpio_level_count < 4U);
  gpio_levels[gpio_level_count++] = level;
  return 0;
}

void vTaskDelay(unsigned ticks) {
  assert(ticks == 500U);
  ++delays;
}

#include "../../targets/esp32-idf/main/main.c"

int main(void) {
  app_main();
  assert(gpio_config_calls == 1U);
  assert(gpio_level_count == 4U);
  assert(gpio_levels[0] == 1U && gpio_levels[1] == 0U);
  assert(gpio_levels[2] == 1U && gpio_levels[3] == 0U);
  assert(delays == 4U);
  return 0;
}
