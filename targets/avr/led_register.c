/*
 * ATmega328P register-level LED example.
 * Compile only with the AVR toolchain and the matching device header.
 */
#include <avr/io.h>
#include <stdint.h>

int main(void) {
  DDRB |= (uint8_t)(1U << DDB5);  // Set PB5 as output.
  for (;;) {
    PORTB ^= (uint8_t)(1U << PORTB5);  // Toggle the LED output bit.
    for (volatile uint32_t delay = 0; delay < 50000UL; ++delay) {
      /* Replace this loop with a hardware timer in production firmware. */
    }
  }
}
