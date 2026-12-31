#include "ctrl_enable_manager/soft_stop_core.hpp"

namespace ctrl_enable_manager
{

bool SoftStopCore::request(std::uint64_t now_ns) noexcept
{
  if (latched()) {
    return false;
  }
  latched_.store(true, std::memory_order_release);
  ++generation_;
  requested_ns_ = now_ns;
  state_ = SoftStopState::kStopping;
  return true;
}

void SoftStopCore::evaluate(bool all_held, std::uint64_t now_ns) noexcept
{
  if (!latched()) {
    return;
  }
  if (all_held) {
    state_ = SoftStopState::kHeld;
  } else if (
    state_ == SoftStopState::kHeld || now_ns < requested_ns_ ||
    now_ns - requested_ns_ > timeout_ns_) {
    state_ = SoftStopState::kUnconfirmed;
  }
}

bool SoftStopCore::release() noexcept
{
  if (state_ != SoftStopState::kHeld) {
    return false;
  }
  ++generation_;
  state_ = SoftStopState::kNormal;
  latched_.store(false, std::memory_order_release);
  return true;
}

}  // namespace ctrl_enable_manager
