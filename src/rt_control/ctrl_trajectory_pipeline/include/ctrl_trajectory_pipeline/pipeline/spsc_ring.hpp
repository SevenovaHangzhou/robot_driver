#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace trajectory_pipeline
{

// Storage is allocated once before starting the producer/consumer. Each index
// has one owner; a third thread must never resize/reset an active ring.
template <class T>
class SpscRing
{
  static_assert(std::is_trivially_copyable_v<T>);
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

public:
  explicit SpscRing(std::size_t capacity) : slots_(capacity)
  {
    if (capacity == 0) throw std::invalid_argument("zero ring capacity");
  }
  std::size_t capacity() const noexcept { return slots_.size(); }
  std::size_t producer_size() const noexcept
  {
    return static_cast<std::size_t>(
      written_.load(std::memory_order_relaxed) - read_.load(std::memory_order_acquire));
  }
  std::size_t consumer_size() const noexcept
  {
    return static_cast<std::size_t>(
      written_.load(std::memory_order_acquire) - read_.load(std::memory_order_relaxed));
  }
  bool full() const noexcept { return producer_size() == slots_.size(); }
  bool push(const T & value) noexcept
  {
    const auto w = written_.load(std::memory_order_relaxed);
    if (w - read_.load(std::memory_order_acquire) == slots_.size()) return false;
    slots_[w % slots_.size()] = value;
    written_.store(w + 1, std::memory_order_release);
    return true;
  }
  const T * front() const noexcept
  {
    const auto r = read_.load(std::memory_order_relaxed);
    if (r == written_.load(std::memory_order_acquire)) return nullptr;
    return &slots_[r % slots_.size()];
  }
  void pop() noexcept
  {
    read_.store(read_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
  }

private:
  std::vector<T> slots_;
  alignas(64) std::atomic<std::uint64_t> written_{0};
  alignas(64) std::atomic<std::uint64_t> read_{0};
};
}  // namespace trajectory_pipeline
