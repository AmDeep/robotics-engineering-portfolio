#ifndef PORTFOLIO_TEST_ESP32_GPIO_H
#define PORTFOLIO_TEST_ESP32_GPIO_H

#include <stdint.h>
typedef int gpio_num_t;
typedef enum { GPIO_MODE_OUTPUT = 1 } gpio_mode_t;
typedef enum { GPIO_PULLUP_DISABLE = 0 } gpio_pullup_t;
typedef enum { GPIO_PULLDOWN_DISABLE = 0 } gpio_pulldown_t;
typedef enum { GPIO_INTR_DISABLE = 0 } gpio_int_type_t;
typedef struct {
  uint64_t pin_bit_mask;
  gpio_mode_t mode;
  gpio_pullup_t pull_up_en;
  gpio_pulldown_t pull_down_en;
  gpio_int_type_t intr_type;
} gpio_config_t;
#define GPIO_NUM_2 2
int gpio_config(const gpio_config_t *config);
int gpio_set_level(gpio_num_t gpio, unsigned level);

#endif
