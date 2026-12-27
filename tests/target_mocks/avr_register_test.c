#include <assert.h>
#include <stdint.h>

uint8_t portfolio_mock_ddrb;
uint8_t portfolio_mock_portb;
#define PORTFOLIO_AVR_NO_MAIN
#include "../../targets/avr/led_register.c"

int main(void) {
  portfolio_avr_led_init();
  assert((portfolio_mock_ddrb & (1U << 5)) != 0U);
  portfolio_avr_led_toggle();
  assert((portfolio_mock_portb & (1U << 5)) != 0U);
  portfolio_avr_led_toggle();
  assert((portfolio_mock_portb & (1U << 5)) == 0U);
  return 0;
}
