#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace portfolio {

struct CanFrame {
  std::uint32_t identifier{};
  bool extended{};
  std::uint8_t length{};
  std::array<std::uint8_t, 8> data{};
};

std::optional<CanFrame> make_can_frame(std::uint32_t identifier, bool extended,
                                       std::span<const std::uint8_t> payload);

struct UsbSetupPacket {
  std::uint8_t request_type{};
  std::uint8_t request{};
  std::uint16_t value{};
  std::uint16_t index{};
  std::uint16_t length{};
};

std::optional<UsbSetupPacket>
parse_usb_setup_packet(std::span<const std::uint8_t> bytes);

enum class DmaState { idle, active, complete, error };

class DmaTransferModel {
 public:
  bool start(std::span<const std::uint8_t> source,
             std::span<std::uint8_t> destination);
  bool complete();
  DmaState state() const;
  std::size_t transferred_bytes() const;
  void set_completion_isr(void (*callback)(bool success, void *context),
                          void *context);

 private:
  std::span<const std::uint8_t> source_{};
  std::span<std::uint8_t> destination_{};
  DmaState state_{DmaState::idle};
  std::size_t transferred_{};
  void (*completion_isr_)(bool success, void *context){};
  void *context_{};
};

}  // namespace portfolio
