/*
 * ATmega328P register-level LED example.
 * Compile only with the AVR toolchain and the matching device header.
 */
#include <avr/io.h>
#include <stdint.h>

void portfolio_avr_led_init(void) {
  DDRB |= (uint8_t)(1U << DDB5);  // Set PB5 as output.
}

void portfolio_avr_led_toggle(void) {
  PORTB ^= (uint8_t)(1U << PORTB5);  // Toggle the LED output bit.
}

#ifndef PORTFOLIO_AVR_NO_MAIN
int main(void) {
  portfolio_avr_led_init();
  for (;;) {
    portfolio_avr_led_toggle();
    for (volatile uint32_t delay = 0; delay < 50000UL; ++delay) {
      /* Replace this loop with a hardware timer in production firmware. */
    }
  }
}
#endif
