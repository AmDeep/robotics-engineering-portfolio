#include <cstdint>
#include <iostream>

int main() {
  constexpr std::uint16_t adc_full_scale = 4095;
  constexpr std::uint16_t adc_code = 2048;
  const double normalized =
      static_cast<double>(adc_code) / static_cast<double>(adc_full_scale);
  const std::uint16_t pwm_basis_points =
      static_cast<std::uint16_t>(normalized * 10000.0);
  std::cout << "native PlatformIO fixture: ADC=" << adc_code
            << "/" << adc_full_scale
            << " PWM=" << pwm_basis_points << " bp\n";
  return pwm_basis_points > 0 && pwm_basis_points < 10000 ? 0 : 1;
}
