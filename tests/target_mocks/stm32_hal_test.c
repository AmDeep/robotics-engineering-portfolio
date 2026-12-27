#include <assert.h>
#include <stdint.h>
#include "main.h"

GPIO_TypeDef portfolio_mock_gpioa = { .id = 1U };
static unsigned toggles;
static uint32_t last_delay;

void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin) {
  assert(port == &portfolio_mock_gpioa);
  assert(pin == GPIO_PIN_5);
  ++toggles;
}

void HAL_Delay(uint32_t milliseconds) {
  last_delay = milliseconds;
}

#include "../../targets/stm32-hal/led_task.c"

int main(void) {
  portfolio_led_task();
  assert(toggles == 1U);
  assert(last_delay == 500U);
  return 0;
}
