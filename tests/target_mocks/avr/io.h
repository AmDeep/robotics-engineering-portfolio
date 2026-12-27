#ifndef PORTFOLIO_TEST_AVR_IO_H
#define PORTFOLIO_TEST_AVR_IO_H

#include <stdint.h>
extern uint8_t portfolio_mock_ddrb;
extern uint8_t portfolio_mock_portb;
#define DDRB portfolio_mock_ddrb
#define PORTB portfolio_mock_portb
#define DDB5 5
#define PORTB5 5

#endif
