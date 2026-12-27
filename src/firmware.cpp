#include "portfolio/firmware.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace portfolio {

std::uint32_t crc32(std::span<const std::uint8_t> bytes) {
  std::uint32_t crc = 0xFFFFFFFFU;
  for (const std::uint8_t byte : bytes) {
    crc ^= byte;
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
  }
  return ~crc;
}

std::vector<std::uint8_t> firmware_signing_bytes(
    std::uint32_t version, std::span<const std::uint8_t> image) {
  if (image.size() > std::numeric_limits<std::uint32_t>::max())
    throw std::length_error("firmware image exceeds signed length field");
  std::vector<std::uint8_t> message;
  message.reserve(8U + image.size());
  for (unsigned byte = 0; byte < 4; ++byte)
    message.push_back(static_cast<std::uint8_t>(version >> (byte * 8U)));
  const auto length = static_cast<std::uint32_t>(image.size());
  for (unsigned byte = 0; byte < 4; ++byte)
    message.push_back(static_cast<std::uint8_t>(length >> (byte * 8U)));
  message.insert(message.end(), image.begin(), image.end());
  return message;
}

DualSlotUpdater::DualSlotUpdater(std::size_t slot_capacity,
                                 std::uint32_t active_version,
                                 std::vector<std::uint8_t> active_image)
    : slot_capacity_(slot_capacity),
      active_version_(active_version),
      active_image_(std::move(active_image)) {
  if (slot_capacity == 0 || active_image_.empty() ||
      active_image_.size() > slot_capacity)
    throw std::invalid_argument("active firmware must fit a nonempty slot");
}

UpdateStatus DualSlotUpdater::stage(
    const FirmwarePackage &package,
    const FirmwareSignatureVerifier &verify_signature) {
  if (pending_) return UpdateStatus::busy;
  if (package.version <= active_version_) return UpdateStatus::downgrade;
  if (package.image.empty() || package.image.size() > slot_capacity_)
    return UpdateStatus::invalid_size;
  if (crc32(package.image) != package.image_crc32)
    return UpdateStatus::crc_mismatch;
  if (package.signature.empty() || !verify_signature ||
      !verify_signature(package.version, package.image, package.signature))
    return UpdateStatus::signature_rejected;
  pending_version_ = package.version;
  pending_image_ = package.image;
  pending_ = true;
  return UpdateStatus::accepted;
}

TrialResult DualSlotUpdater::finish_trial(bool application_health_check_passed) {
  if (!pending_) return TrialResult::no_pending_image;
  if (!application_health_check_passed) {
    pending_image_.clear();
    pending_version_ = 0;
    pending_ = false;
    return TrialResult::rolled_back;
  }
  active_image_.swap(pending_image_);
  active_version_ = pending_version_;
  pending_image_.clear();
  pending_version_ = 0;
  pending_ = false;
  return TrialResult::activated;
}

std::uint32_t DualSlotUpdater::active_version() const { return active_version_; }
const std::vector<std::uint8_t> &DualSlotUpdater::active_image() const {
  return active_image_;
}
bool DualSlotUpdater::has_pending_image() const { return pending_; }

FlashEmulator::FlashEmulator(std::size_t size_bytes,
                             std::size_t page_size_bytes)
    : page_size_bytes_(page_size_bytes),
      bytes_(size_bytes, 0xFFU),
      erase_counts_(page_size_bytes == 0 ? 0
                                        : (size_bytes + page_size_bytes - 1) /
                                              page_size_bytes) {
  if (size_bytes == 0 || page_size_bytes == 0 || size_bytes % page_size_bytes != 0)
    throw std::invalid_argument("flash size must be a positive page multiple");
}

bool FlashEmulator::erase_page(std::size_t page_index) {
  if (page_index >= erase_counts_.size()) return false;
  const std::size_t offset = page_index * page_size_bytes_;
  std::fill(bytes_.begin() + static_cast<std::ptrdiff_t>(offset),
            bytes_.begin() + static_cast<std::ptrdiff_t>(offset + page_size_bytes_),
            0xFFU);
  ++erase_counts_[page_index];
  return true;
}

bool FlashEmulator::program(std::size_t offset,
                            std::span<const std::uint8_t> bytes) {
  if (offset > bytes_.size() || bytes.size() > bytes_.size() - offset)
    return false;
  for (std::size_t i = 0; i < bytes.size(); ++i)
    if ((bytes_[offset + i] & bytes[i]) != bytes[i]) return false;
  for (std::size_t i = 0; i < bytes.size(); ++i) bytes_[offset + i] &= bytes[i];
  return true;
}

std::span<const std::uint8_t> FlashEmulator::read(std::size_t offset,
                                                  std::size_t length) const {
  if (offset > bytes_.size() || length > bytes_.size() - offset)
    throw std::out_of_range("flash read exceeds device bounds");
  return {bytes_.data() + offset, length};
}

std::size_t FlashEmulator::erase_count(std::size_t page_index) const {
  if (page_index >= erase_counts_.size())
    throw std::out_of_range("flash page index exceeds device bounds");
  return erase_counts_[page_index];
}

SafetyState SafetySupervisor::update(double temperature_c, bool sensor_valid,
                                     bool emergency_stop_requested) {
  if (emergency_stop_requested) {
    state_ = SafetyState::emergency_stop;
  } else if (state_ == SafetyState::emergency_stop ||
             state_ == SafetyState::fault_latched) {
    return state_;
  } else if (!sensor_valid || !std::isfinite(temperature_c) ||
             temperature_c >= 85.0) {
    state_ = SafetyState::fault_latched;
  } else if (temperature_c >= 60.0) {
    state_ = SafetyState::warning;
  } else if (state_ == SafetyState::warning && temperature_c > 55.0) {
    state_ = SafetyState::warning;
  } else {
    state_ = SafetyState::normal;
  }
  return state_;
}

bool SafetySupervisor::reset(bool operator_confirmed, bool emergency_stop_released,
                             double temperature_c, bool sensor_valid) {
  if (!operator_confirmed || !emergency_stop_released || !sensor_valid ||
      !std::isfinite(temperature_c) || temperature_c >= 55.0)
    return false;
  state_ = SafetyState::normal;
  return true;
}

SafetyState SafetySupervisor::state() const { return state_; }

PowerMode choose_power_mode(bool runnable_work, bool peripheral_busy,
                            bool wake_source_available,
                            std::uint64_t idle_time_us) {
  if (runnable_work || peripheral_busy) return PowerMode::active;
  if (!wake_source_available) return PowerMode::active;
  if (idle_time_us >= 50000U)
    return PowerMode::deep_sleep;
  if (idle_time_us >= 2000U) return PowerMode::light_sleep;
  return PowerMode::active;
}

}  // namespace portfolio
