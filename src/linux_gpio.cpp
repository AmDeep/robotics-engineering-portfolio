#include "portfolio/linux_gpio.hpp"

#include <cerrno>
#include <cstring>
#include <sstream>

#if defined(__linux__) && __has_include(<linux/gpio.h>)
#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>
#define PORTFOLIO_HAS_GPIO_V2 1
#else
#define PORTFOLIO_HAS_GPIO_V2 0
#endif

namespace portfolio {

LinuxGpioInput::~LinuxGpioInput() { close(); }

bool LinuxGpioInput::request(const std::string &chip_path,
                             std::uint32_t line_offset, std::string &error) {
  close();
#if PORTFOLIO_HAS_GPIO_V2
  chip_fd_ = ::open(chip_path.c_str(), O_RDONLY | O_CLOEXEC);
  if (chip_fd_ < 0) {
    error = "open " + chip_path + ": " + std::strerror(errno);
    return false;
  }
  gpio_v2_line_request request{};
  request.offsets[0] = line_offset;
  request.num_lines = 1;
  request.config.flags = GPIO_V2_LINE_FLAG_INPUT;
  std::strncpy(request.consumer, "robotics-portfolio",
               sizeof(request.consumer) - 1U);
  if (::ioctl(chip_fd_, GPIO_V2_GET_LINE_IOCTL, &request) < 0) {
    error = "GPIO_V2_GET_LINE_IOCTL: " + std::string(std::strerror(errno));
    close();
    return false;
  }
  line_fd_ = request.fd;
  return true;
#else
  (void)chip_path;
  (void)line_offset;
  error = "Linux GPIO character-device v2 headers are unavailable at build time";
  return false;
#endif
}

bool LinuxGpioInput::read(bool &value, std::string &error) const {
#if PORTFOLIO_HAS_GPIO_V2
  if (line_fd_ < 0) {
    error = "GPIO line has not been requested";
    return false;
  }
  gpio_v2_line_values values{};
  values.mask = 1U;
  if (::ioctl(line_fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &values) < 0) {
    error = "GPIO_V2_LINE_GET_VALUES_IOCTL: " + std::string(std::strerror(errno));
    return false;
  }
  value = (values.bits & 1U) != 0U;
  return true;
#else
  (void)value;
  error = "Linux GPIO character-device v2 support is unavailable";
  return false;
#endif
}

void LinuxGpioInput::close() {
#if PORTFOLIO_HAS_GPIO_V2
  if (line_fd_ >= 0) ::close(line_fd_);
  if (chip_fd_ >= 0) ::close(chip_fd_);
#endif
  line_fd_ = -1;
  chip_fd_ = -1;
}

}  // namespace portfolio
