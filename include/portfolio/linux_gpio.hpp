#pragma once

#include <cstdint>
#include <string>

namespace portfolio {

class LinuxGpioInput {
 public:
  LinuxGpioInput() = default;
  ~LinuxGpioInput();
  LinuxGpioInput(const LinuxGpioInput &) = delete;
  LinuxGpioInput &operator=(const LinuxGpioInput &) = delete;

  bool request(const std::string &chip_path, std::uint32_t line_offset,
               std::string &error);
  bool read(bool &value, std::string &error) const;
  void close();

 private:
  int chip_fd_{-1};
  int line_fd_{-1};
};

}  // namespace portfolio
