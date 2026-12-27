#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace portfolio {

std::uint32_t crc32(std::span<const std::uint8_t> bytes);
std::vector<std::uint8_t>
firmware_signing_bytes(std::uint32_t version,
                       std::span<const std::uint8_t> image);

struct FirmwarePackage {
  std::uint32_t version{};
  std::vector<std::uint8_t> image;
  std::uint32_t image_crc32{};
  std::vector<std::uint8_t> signature;
};

using FirmwareSignatureVerifier = std::function<bool(
    std::uint32_t version, std::span<const std::uint8_t> image,
    std::span<const std::uint8_t> signature)>;
// A production verifier must authenticate firmware_signing_bytes(version,
// image), not only the image bytes or its non-cryptographic CRC.

enum class UpdateStatus {
  accepted,
  busy,
  downgrade,
  invalid_size,
  crc_mismatch,
  signature_rejected
};

enum class TrialResult { no_pending_image, activated, rolled_back };

class DualSlotUpdater {
 public:
  DualSlotUpdater(std::size_t slot_capacity, std::uint32_t active_version,
                  std::vector<std::uint8_t> active_image);

  UpdateStatus stage(const FirmwarePackage &package,
                     const FirmwareSignatureVerifier &verify_signature);
  TrialResult finish_trial(bool application_health_check_passed);
  std::uint32_t active_version() const;
  const std::vector<std::uint8_t> &active_image() const;
  bool has_pending_image() const;

 private:
  std::size_t slot_capacity_;
  std::uint32_t active_version_;
  std::vector<std::uint8_t> active_image_;
  std::uint32_t pending_version_{};
  std::vector<std::uint8_t> pending_image_;
  bool pending_{};
};

class FlashEmulator {
 public:
  FlashEmulator(std::size_t size_bytes, std::size_t page_size_bytes);
  bool erase_page(std::size_t page_index);
  bool program(std::size_t offset, std::span<const std::uint8_t> bytes);
  std::span<const std::uint8_t> read(std::size_t offset,
                                    std::size_t length) const;
  std::size_t erase_count(std::size_t page_index) const;

 private:
  std::size_t page_size_bytes_;
  std::vector<std::uint8_t> bytes_;
  std::vector<std::size_t> erase_counts_;
};

template <std::size_t SlotCount = 4>
class EepromJournal {
  static_assert(SlotCount > 1);

 public:
  void write(std::uint32_t value) {
    Entry &entry = entries_[next_slot_];
    entry.sequence = next_sequence_++;
    entry.value = value;
    entry.checksum = checksum(entry.sequence, entry.value);
    entry.valid = true;
    ++wear_[next_slot_];
    next_slot_ = (next_slot_ + 1) % SlotCount;
  }

  std::optional<std::uint32_t> latest() const {
    const Entry *best = nullptr;
    for (const auto &entry : entries_) {
      if (!entry.valid || entry.checksum != checksum(entry.sequence, entry.value))
        continue;
      if (best == nullptr || entry.sequence > best->sequence) best = &entry;
    }
    if (best == nullptr) return std::nullopt;
    return best->value;
  }

  std::array<std::size_t, SlotCount> wear_counts() const { return wear_; }

 private:
  struct Entry {
    std::uint32_t sequence{};
    std::uint32_t value{};
    std::uint32_t checksum{};
    bool valid{};
  };

  static std::uint32_t checksum(std::uint32_t sequence, std::uint32_t value) {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (const std::uint32_t word : {sequence, value}) {
      for (unsigned byte_index = 0; byte_index < 4; ++byte_index) {
        crc ^= (word >> (byte_index * 8U)) & 0xFFU;
        for (unsigned bit = 0; bit < 8; ++bit)
          crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
      }
    }
    return ~crc;
  }

  std::array<Entry, SlotCount> entries_{};
  std::array<std::size_t, SlotCount> wear_{};
  std::size_t next_slot_{};
  std::uint32_t next_sequence_{};
};

enum class SafetyState { normal, warning, fault_latched, emergency_stop };

class SafetySupervisor {
 public:
  SafetyState update(double temperature_c, bool sensor_valid,
                     bool emergency_stop_requested);
  bool reset(bool operator_confirmed, bool emergency_stop_released,
             double temperature_c, bool sensor_valid);
  SafetyState state() const;

 private:
  SafetyState state_{SafetyState::normal};
};

enum class PowerMode { active, light_sleep, deep_sleep };

PowerMode choose_power_mode(bool runnable_work, bool peripheral_busy,
                            bool wake_source_available,
                            std::uint64_t idle_time_us);

}  // namespace portfolio
