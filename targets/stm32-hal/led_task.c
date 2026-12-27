/*
 * STM32 HAL example. Add this source to a CubeIDE project generated for a
 * board whose status LED is GPIOA pin 5, then adapt the pin for that board.
 */
#include "main.h"

void portfolio_led_task(void) {
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
  HAL_Delay(500);
}
