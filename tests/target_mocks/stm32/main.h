#ifndef PORTFOLIO_TEST_STM32_MAIN_H
#define PORTFOLIO_TEST_STM32_MAIN_H

#include <stdint.h>
typedef struct { unsigned id; } GPIO_TypeDef;
extern GPIO_TypeDef portfolio_mock_gpioa;
#define GPIOA (&portfolio_mock_gpioa)
#define GPIO_PIN_5 (1U << 5)
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
void HAL_Delay(uint32_t milliseconds);

#endif
