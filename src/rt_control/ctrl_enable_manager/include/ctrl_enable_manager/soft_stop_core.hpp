#ifndef CTRL_ENABLE_MANAGER__SOFT_STOP_CORE_HPP_
#define CTRL_ENABLE_MANAGER__SOFT_STOP_CORE_HPP_

#include <atomic>
#include <cstdint>

namespace ctrl_enable_manager
{

enum class SoftStopState : std::uint8_t { kNormal, kStopping, kHeld, kUnconfirmed };

// The soft-stop latch. Written by one callback group; latched() may be read by any thread.
class SoftStopCore final
{
public:
  void configure(std::uint64_t confirm_timeout_ns) noexcept { timeout_ns_ = confirm_timeout_ns; }
  // True when this request latched; a repeated request changes nothing.
  bool request(std::uint64_t now_ns) noexcept;
  // Evidence of this moment: every motion group holds and is measured at rest.
  void evaluate(bool all_held, std::uint64_t now_ns) noexcept;
  // Only from kHeld. It opens the permission; it neither enables nor resumes anything.
  bool release() noexcept;

  [[nodiscard]] SoftStopState state() const noexcept { return state_; }
  [[nodiscard]] std::uint64_t generation() const noexcept { return generation_; }
  [[nodiscard]] bool latched() const noexcept { return latched_.load(std::memory_order_acquire); }

private:
  std::uint64_t timeout_ns_{0U};
  std::uint64_t requested_ns_{0U};
  // Changes on every latch and release.
  std::uint64_t generation_{1U};
  SoftStopState state_{SoftStopState::kNormal};
  std::atomic_bool latched_{false};
};

}  // namespace ctrl_enable_manager

#endif  // CTRL_ENABLE_MANAGER__SOFT_STOP_CORE_HPP_
