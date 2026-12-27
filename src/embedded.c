#include "portfolio/embedded.h"

#include <stdatomic.h>
#include <math.h>
#include <string.h>

bool led_configure_output(gpio_port_t *port, unsigned pin) {
  if (port == NULL || pin >= 16U) return false;
  const uint32_t shift = (uint32_t)pin * 2U;
  port->moder = (port->moder & ~(3U << shift)) | (1U << shift);
  return true;
}

bool led_write(gpio_port_t *port, unsigned pin, bool on) {
  if (port == NULL || pin >= 32U) return false;
  const uint32_t mask = 1U << pin;
  if (on)
    port->odr |= mask;
  else
    port->odr &= ~mask;
  return true;
}

bool led_toggle(gpio_port_t *port, unsigned pin) {
  if (port == NULL || pin >= 32U) return false;
  port->odr ^= 1U << pin;
  return true;
}

int32_t tmp102_register_to_millidegrees(uint16_t register_word) {
  int32_t code = (int32_t)(register_word >> 4U);
  if ((code & 0x0800) != 0) code -= 4096;
  const int32_t scaled = code * 625;
  return scaled >= 0 ? (scaled + 5) / 10 : (scaled - 5) / 10;
}

bool tmp102_read_millidegrees(i2c_read_word_fn read_word, void *context,
                              uint8_t address_7bit,
                              int32_t *temperature_millidegrees) {
  if (read_word == NULL || temperature_millidegrees == NULL ||
      address_7bit > 0x7FU)
    return false;
  uint16_t register_word = 0U;
  if (!read_word(context, address_7bit, 0x00U, &register_word)) return false;
  *temperature_millidegrees =
      tmp102_register_to_millidegrees(register_word);
  return true;
}

bool thermistor_adc_to_millidegrees(uint16_t adc_counts,
                                    uint16_t adc_full_scale_counts,
                                    uint32_t reference_millivolts,
                                    double fixed_resistance_ohms,
                                    double beta_kelvin,
                                    double nominal_resistance_ohms,
                                    double nominal_temperature_kelvin,
                                    int32_t *temperature_millidegrees) {
  if (temperature_millidegrees == NULL || adc_full_scale_counts == 0U ||
      adc_counts == 0U || adc_counts >= adc_full_scale_counts ||
      reference_millivolts == 0U || fixed_resistance_ohms <= 0.0 ||
      beta_kelvin <= 0.0 || nominal_resistance_ohms <= 0.0 ||
      nominal_temperature_kelvin <= 0.0)
    return false;
  const double voltage_millivolts =
      (double)reference_millivolts * (double)adc_counts /
      (double)adc_full_scale_counts;
  const double resistance =
      fixed_resistance_ohms * voltage_millivolts /
      ((double)reference_millivolts - voltage_millivolts);
  const double inverse_kelvin =
      1.0 / nominal_temperature_kelvin +
      log(resistance / nominal_resistance_ohms) / beta_kelvin;
  if (inverse_kelvin <= 0.0 || !isfinite(inverse_kelvin)) return false;
  const double celsius = 1.0 / inverse_kelvin - 273.15;
  if (!isfinite(celsius) || celsius < -273.15 || celsius > 1000.0)
    return false;
  *temperature_millidegrees = (int32_t)llround(celsius * 1000.0);
  return true;
}

uint32_t pwm_auto_reload(uint32_t timer_clock_hz, uint32_t prescaler,
                         uint32_t pwm_frequency_hz) {
  if (pwm_frequency_hz == 0U || prescaler == UINT32_MAX) return 0U;
  const uint64_t timer_tick_hz =
      (uint64_t)timer_clock_hz / ((uint64_t)prescaler + 1U);
  const uint64_t period = timer_tick_hz / pwm_frequency_hz;
  if (period == 0U || period - 1U > UINT32_MAX) return 0U;
  return (uint32_t)(period - 1U);
}

uint32_t pwm_compare_from_basis_points(uint32_t auto_reload,
                                       uint16_t duty_basis_points) {
  if (duty_basis_points > 10000U) duty_basis_points = 10000U;
  const uint64_t period = (uint64_t)auto_reload + 1U;
  return (uint32_t)((period * duty_basis_points + 5000U) / 10000U);
}

bool motor_hbridge_from_basis_points(int16_t signed_command,
                                     bool *input_a_pwm, bool *input_b_pwm,
                                     uint16_t *duty_basis_points) {
  if (input_a_pwm == NULL || input_b_pwm == NULL ||
      duty_basis_points == NULL || signed_command < -10000 ||
      signed_command > 10000)
    return false;
  *input_a_pwm = signed_command > 0;
  *input_b_pwm = signed_command < 0;
  *duty_basis_points = (uint16_t)(signed_command < 0 ? -signed_command
                                                     : signed_command);
  return true;
}

uint32_t uart_brr_from_clock(uint32_t peripheral_clock_hz,
                             uint32_t baud_rate) {
  if (peripheral_clock_hz == 0U || baud_rate == 0U) return 0U;
  return (uint32_t)(((uint64_t)peripheral_clock_hz + baud_rate / 2U) /
                    baud_rate);
}

uint32_t uart_actual_baud(uint32_t peripheral_clock_hz, uint32_t brr) {
  if (peripheral_clock_hz == 0U || brr == 0U) return 0U;
  return peripheral_clock_hz / brr;
}

void uart_ring_init(uart_ring_t *ring) {
  if (ring == NULL) return;
  memset(ring->bytes, 0, sizeof(ring->bytes));
  ring->head = 0U;
  ring->tail = 0U;
  ring->overflow_count = 0U;
}

bool uart_ring_push_isr(uart_ring_t *ring, uint8_t byte) {
  if (ring == NULL) return false;
  const uint8_t head = ring->head;
  const uint8_t next = (uint8_t)((head + 1U) & (UART_RING_STORAGE - 1U));
  if (next == ring->tail) {
    ++ring->overflow_count;
    return false;
  }
  ring->bytes[head] = byte;
  atomic_signal_fence(memory_order_release);
  ring->head = next;
  return true;
}

bool uart_ring_pop(uart_ring_t *ring, uint8_t *byte_out) {
  if (ring == NULL || byte_out == NULL) return false;
  const uint8_t tail = ring->tail;
  if (tail == ring->head) return false;
  atomic_signal_fence(memory_order_acquire);
  *byte_out = ring->bytes[tail];
  ring->tail =
      (uint8_t)((tail + 1U) & (UART_RING_STORAGE - 1U));
  return true;
}

uint16_t crc16_ccitt(const uint8_t *data, size_t length) {
  if (data == NULL && length != 0U) return 0U;
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)data[i] << 8U;
    for (unsigned bit = 0; bit < 8U; ++bit) {
      crc = (crc & 0x8000U) != 0U
                ? (uint16_t)((crc << 1U) ^ 0x1021U)
                : (uint16_t)(crc << 1U);
    }
  }
  return crc;
}

static void put_u32_le(uint8_t *bytes, uint32_t value) {
  bytes[0] = (uint8_t)value;
  bytes[1] = (uint8_t)(value >> 8U);
  bytes[2] = (uint8_t)(value >> 16U);
  bytes[3] = (uint8_t)(value >> 24U);
}

static uint32_t get_u32_le(const uint8_t *bytes) {
  return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) |
         ((uint32_t)bytes[2] << 16U) | ((uint32_t)bytes[3] << 24U);
}

bool data_logger_encode_record(uint32_t timestamp_ms,
                               int32_t temperature_millidegrees,
                               int32_t encoder_ticks,
                               uint8_t sector[LOGGER_SECTOR_BYTES]) {
  if (sector == NULL) return false;
  memset(sector, 0, LOGGER_SECTOR_BYTES);
  sector[0] = 'R';
  sector[1] = 'B';
  sector[2] = 'T';
  sector[3] = '1';
  put_u32_le(&sector[4], timestamp_ms);
  put_u32_le(&sector[8], (uint32_t)temperature_millidegrees);
  put_u32_le(&sector[12], (uint32_t)encoder_ticks);
  const uint16_t crc = crc16_ccitt(sector, 16U);
  sector[16] = (uint8_t)crc;
  sector[17] = (uint8_t)(crc >> 8U);
  return true;
}

bool data_logger_decode_record(const uint8_t sector[LOGGER_SECTOR_BYTES],
                               uint32_t *timestamp_ms,
                               int32_t *temperature_millidegrees,
                               int32_t *encoder_ticks) {
  if (sector == NULL || timestamp_ms == NULL ||
      temperature_millidegrees == NULL || encoder_ticks == NULL)
    return false;
  if (sector[0] != 'R' || sector[1] != 'B' || sector[2] != 'T' ||
      sector[3] != '1')
    return false;
  const uint16_t stored_crc =
      (uint16_t)sector[16] | (uint16_t)((uint16_t)sector[17] << 8U);
  if (stored_crc != crc16_ccitt(sector, 16U)) return false;
  *timestamp_ms = get_u32_le(&sector[4]);
  *temperature_millidegrees = (int32_t)get_u32_le(&sector[8]);
  *encoder_ticks = (int32_t)get_u32_le(&sector[12]);
  return true;
}

void data_logger_init(data_logger_t *logger, logger_write_sector_fn writer,
                      void *context, uint32_t first_sector) {
  if (logger == NULL) return;
  logger->write_sector = writer;
  logger->context = context;
  logger->next_sector = first_sector;
  logger->failed_writes = 0U;
}

bool data_logger_append(data_logger_t *logger, uint32_t timestamp_ms,
                        int32_t temperature_millidegrees,
                        int32_t encoder_ticks) {
  if (logger == NULL || logger->write_sector == NULL) return false;
  if (logger->next_sector == UINT32_MAX) {
    ++logger->failed_writes;
    return false;
  }
  uint8_t sector[LOGGER_SECTOR_BYTES];
  if (!data_logger_encode_record(timestamp_ms, temperature_millidegrees,
                                 encoder_ticks, sector))
    return false;
  if (!logger->write_sector(logger->context, logger->next_sector, sector)) {
    ++logger->failed_writes;
    return false;
  }
  ++logger->next_sector;
  return true;
}
