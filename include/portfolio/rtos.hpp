#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <vector>

namespace portfolio {

template <typename T, std::size_t Capacity>
class BoundedQueue {
  static_assert(Capacity > 0);

 public:
  bool try_push(const T &value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (size_ == Capacity) return false;
    items_[tail_] = value;
    tail_ = (tail_ + 1) % Capacity;
    ++size_;
    not_empty_.notify_one();
    return true;
  }

  std::optional<T> try_pop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (size_ == 0) return std::nullopt;
    T value = items_[head_];
    head_ = (head_ + 1) % Capacity;
    --size_;
    not_full_.notify_one();
    return value;
  }

  template <typename Rep, typename Period>
  bool push_for(const T &value,
                const std::chrono::duration<Rep, Period> &timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!not_full_.wait_for(lock, timeout, [this] { return size_ < Capacity; }))
      return false;
    items_[tail_] = value;
    tail_ = (tail_ + 1) % Capacity;
    ++size_;
    not_empty_.notify_one();
    return true;
  }

  template <typename Rep, typename Period>
  std::optional<T> pop_for(
      const std::chrono::duration<Rep, Period> &timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!not_empty_.wait_for(lock, timeout, [this] { return size_ > 0; }))
      return std::nullopt;
    T value = items_[head_];
    head_ = (head_ + 1) % Capacity;
    --size_;
    not_full_.notify_one();
    return value;
  }

  std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return size_;
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable not_empty_;
  std::condition_variable not_full_;
  std::array<T, Capacity> items_{};
  std::size_t head_{};
  std::size_t tail_{};
  std::size_t size_{};
};

class CountingSemaphore {
 public:
  explicit CountingSemaphore(std::size_t maximum, std::size_t initial = 0);
  bool release(std::size_t count = 1);
  bool try_acquire();

  template <typename Rep, typename Period>
  bool acquire_for(const std::chrono::duration<Rep, Period> &timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!available_.wait_for(lock, timeout, [this] { return count_ > 0; }))
      return false;
    --count_;
    return true;
  }

 private:
  std::mutex mutex_;
  std::condition_variable available_;
  std::size_t count_;
  std::size_t maximum_;
};

struct ScheduledTask {
  int id{};
  int priority{};
  int period_ticks{1};
};

std::optional<int> highest_priority_ready_task(
    const std::vector<ScheduledTask> &tasks, int tick);

}  // namespace portfolio
