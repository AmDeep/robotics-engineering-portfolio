#ifndef PORTFOLIO_EMBEDDED_H
#define PORTFOLIO_EMBEDDED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  volatile uint32_t moder;
  volatile uint32_t idr;
  volatile uint32_t odr;
} gpio_port_t;

bool led_configure_output(gpio_port_t *port, unsigned pin);
bool led_write(gpio_port_t *port, unsigned pin, bool on);
bool led_toggle(gpio_port_t *port, unsigned pin);

int32_t tmp102_register_to_millidegrees(uint16_t register_word);
typedef bool (*i2c_read_word_fn)(void *context, uint8_t address_7bit,
                                 uint8_t register_address,
                                 uint16_t *word_out);
bool tmp102_read_millidegrees(i2c_read_word_fn read_word, void *context,
                              uint8_t address_7bit,
                              int32_t *temperature_millidegrees);
bool thermistor_adc_to_millidegrees(uint16_t adc_counts,
                                    uint16_t adc_full_scale_counts,
                                    uint32_t reference_millivolts,
                                    double fixed_resistance_ohms,
                                    double beta_kelvin,
                                    double nominal_resistance_ohms,
                                    double nominal_temperature_kelvin,
                                    int32_t *temperature_millidegrees);

uint32_t pwm_auto_reload(uint32_t timer_clock_hz, uint32_t prescaler,
                         uint32_t pwm_frequency_hz);
uint32_t pwm_compare_from_basis_points(uint32_t auto_reload,
                                       uint16_t duty_basis_points);
bool motor_hbridge_from_basis_points(int16_t signed_command,
                                     bool *input_a_pwm, bool *input_b_pwm,
                                     uint16_t *duty_basis_points);
uint32_t uart_brr_from_clock(uint32_t peripheral_clock_hz,
                             uint32_t baud_rate);
uint32_t uart_actual_baud(uint32_t peripheral_clock_hz, uint32_t brr);

#define UART_RING_STORAGE 64
typedef struct {
  uint8_t bytes[UART_RING_STORAGE];
  volatile uint8_t head;
  volatile uint8_t tail;
  uint32_t overflow_count;
} uart_ring_t;

void uart_ring_init(uart_ring_t *ring);
bool uart_ring_push_isr(uart_ring_t *ring, uint8_t byte);
bool uart_ring_pop(uart_ring_t *ring, uint8_t *byte_out);
uint16_t crc16_ccitt(const uint8_t *data, size_t length);

#define LOGGER_SECTOR_BYTES 512
typedef bool (*logger_write_sector_fn)(void *context, uint32_t sector_index,
                                       const uint8_t sector[LOGGER_SECTOR_BYTES]);

typedef struct {
  logger_write_sector_fn write_sector;
  void *context;
  uint32_t next_sector;
  uint32_t failed_writes;
} data_logger_t;

void data_logger_init(data_logger_t *logger, logger_write_sector_fn writer,
                      void *context, uint32_t first_sector);
bool data_logger_append(data_logger_t *logger, uint32_t timestamp_ms,
                        int32_t temperature_millidegrees,
                        int32_t encoder_ticks);
bool data_logger_encode_record(uint32_t timestamp_ms,
                               int32_t temperature_millidegrees,
                               int32_t encoder_ticks,
                               uint8_t sector[LOGGER_SECTOR_BYTES]);
bool data_logger_decode_record(const uint8_t sector[LOGGER_SECTOR_BYTES],
                               uint32_t *timestamp_ms,
                               int32_t *temperature_millidegrees,
                               int32_t *encoder_ticks);

#ifdef __cplusplus
}
#endif

#endif
