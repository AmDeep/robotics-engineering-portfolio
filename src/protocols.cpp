#include "portfolio/protocols.hpp"

#include <algorithm>
#include <cstring>

namespace portfolio {

std::optional<CanFrame> make_can_frame(
    std::uint32_t identifier, bool extended,
    std::span<const std::uint8_t> payload) {
  const std::uint32_t max_identifier = extended ? 0x1FFFFFFFU : 0x7FFU;
  if (identifier > max_identifier || payload.size() > 8U) return std::nullopt;
  CanFrame frame;
  frame.identifier = identifier;
  frame.extended = extended;
  frame.length = static_cast<std::uint8_t>(payload.size());
  std::copy(payload.begin(), payload.end(), frame.data.begin());
  return frame;
}

std::optional<UsbSetupPacket>
parse_usb_setup_packet(std::span<const std::uint8_t> bytes) {
  if (bytes.size() != 8U) return std::nullopt;
  const auto little_endian = [&bytes](std::size_t offset) -> std::uint16_t {
    const std::uint32_t low = bytes[offset];
    const std::uint32_t high =
        static_cast<std::uint32_t>(bytes[offset + 1]) << 8U;
    return static_cast<std::uint16_t>(low | high);
  };
  return UsbSetupPacket{bytes[0], bytes[1], little_endian(2),
                        little_endian(4), little_endian(6)};
}

bool DmaTransferModel::start(std::span<const std::uint8_t> source,
                             std::span<std::uint8_t> destination) {
  if (state_ == DmaState::active) return false;
  if (source.empty() || source.size() > destination.size()) {
    state_ = DmaState::error;
    if (completion_isr_ != nullptr) completion_isr_(false, context_);
    return false;
  }
  source_ = source;
  destination_ = destination;
  transferred_ = 0;
  state_ = DmaState::active;
  return true;
}

bool DmaTransferModel::complete() {
  if (state_ != DmaState::active) return false;
  std::memmove(destination_.data(), source_.data(), source_.size());
  transferred_ = source_.size();
  state_ = DmaState::complete;
  if (completion_isr_ != nullptr) completion_isr_(true, context_);
  source_ = {};
  destination_ = {};
  return true;
}

DmaState DmaTransferModel::state() const { return state_; }
std::size_t DmaTransferModel::transferred_bytes() const { return transferred_; }

void DmaTransferModel::set_completion_isr(
    void (*callback)(bool success, void *context), void *context) {
  completion_isr_ = callback;
  context_ = context;
}

}  // namespace portfolio
