#pragma once

#include <cstdint>
#include <string>

namespace portfolio {

enum class LogicGate { and_gate, or_gate, xor_gate, nand_gate };
bool evaluate_gate(LogicGate gate, bool input_a, bool input_b);
std::uint32_t update_register_field(std::uint32_t current,
                                    std::uint32_t mask,
                                    std::uint32_t value);
bool has_even_parity(std::uint32_t value);
std::string binary_string(std::uint32_t value, unsigned width);
double divider_output_volts(double input_volts, double upper_ohms,
                            double lower_ohms);
double rc_cutoff_hz(double resistance_ohms, double capacitance_farads);
std::uint16_t dac_code_from_millivolts(std::uint32_t input_millivolts,
                                       std::uint32_t reference_millivolts,
                                       std::uint16_t resolution_bits);

}  // namespace portfolio
