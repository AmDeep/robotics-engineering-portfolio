#include "portfolio/electronics.hpp"

#include <cmath>
#include <stdexcept>

namespace portfolio {

bool evaluate_gate(LogicGate gate, bool input_a, bool input_b) {
  switch (gate) {
    case LogicGate::and_gate:
      return input_a && input_b;
    case LogicGate::or_gate:
      return input_a || input_b;
    case LogicGate::xor_gate:
      return input_a != input_b;
    case LogicGate::nand_gate:
      return !(input_a && input_b);
  }
  throw std::invalid_argument("unsupported logic gate");
}

std::uint32_t update_register_field(std::uint32_t current, std::uint32_t mask,
                                    std::uint32_t value) {
  return (current & ~mask) | (value & mask);
}

bool has_even_parity(std::uint32_t value) {
  value ^= value >> 16U;
  value ^= value >> 8U;
  value ^= value >> 4U;
  value &= 0xFU;
  return ((0x6996U >> value) & 1U) == 0U;
}

std::string binary_string(std::uint32_t value, unsigned width) {
  if (width == 0U || width > 32U)
    throw std::invalid_argument("binary width must be between 1 and 32");
  std::string result(width, '0');
  for (unsigned bit = 0; bit < width; ++bit)
    if ((value >> bit) & 1U) result[width - bit - 1U] = '1';
  return result;
}

double divider_output_volts(double input_volts, double upper_ohms,
                            double lower_ohms) {
  if (input_volts < 0.0 || upper_ohms <= 0.0 || lower_ohms <= 0.0)
    throw std::invalid_argument("divider input and resistances must be positive");
  return input_volts * lower_ohms / (upper_ohms + lower_ohms);
}

double rc_cutoff_hz(double resistance_ohms, double capacitance_farads) {
  if (resistance_ohms <= 0.0 || capacitance_farads <= 0.0)
    throw std::invalid_argument("RC values must be positive");
  return 1.0 / (2.0 * 3.14159265358979323846 * resistance_ohms *
                capacitance_farads);
}

std::uint16_t dac_code_from_millivolts(std::uint32_t input_millivolts,
                                       std::uint32_t reference_millivolts,
                                       std::uint16_t resolution_bits) {
  if (reference_millivolts == 0U || resolution_bits == 0U ||
      resolution_bits > 16U)
    throw std::invalid_argument("DAC reference and resolution are invalid");
  const std::uint32_t max_code = (1U << resolution_bits) - 1U;
  const std::uint32_t clamped =
      input_millivolts > reference_millivolts ? reference_millivolts
                                               : input_millivolts;
  return static_cast<std::uint16_t>(
      (static_cast<std::uint64_t>(clamped) * max_code +
       reference_millivolts / 2U) /
      reference_millivolts);
}

}  // namespace portfolio
