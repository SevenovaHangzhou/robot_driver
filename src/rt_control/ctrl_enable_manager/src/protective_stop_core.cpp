#include "ctrl_enable_manager/protective_stop_core.hpp"

namespace ctrl_enable_manager
{

bool ProtectiveStopCore::configure(std::size_t group_count) noexcept
{
  if (group_count == 0U || group_count > kMaxGroups) {
    return false;
  }
  for (std::size_t index = 0U; index < kMaxGroups; ++index) {
    groups_[index].store(ProtectiveStopGroupState::kUnknown, std::memory_order_release);
  }
  group_count_.store(group_count, std::memory_order_release);
  generation_.store(kInitialGeneration, std::memory_order_release);
  stop_initializing_.store(false, std::memory_order_release);
  state_.store(ProtectiveStopState::kNormal, std::memory_order_release);
  return true;
}

bool ProtectiveStopCore::requestStop() noexcept
{
  if (group_count_.load(std::memory_order_acquire) == 0U) {
    return false;
  }
  bool expected_initializing = false;
  if (!stop_initializing_.compare_exchange_strong(
        expected_initializing, true, std::memory_order_acq_rel, std::memory_order_acquire)) {
    return false;
  }
  auto expected = ProtectiveStopState::kNormal;
  if (!state_.compare_exchange_strong(
        expected, ProtectiveStopState::kStopping, std::memory_order_acq_rel,
        std::memory_order_acquire)) {
    stop_initializing_.store(false, std::memory_order_release);
    return false;
  }
  for (std::size_t index = 0U; index < groupCount(); ++index) {
    groups_[index].store(ProtectiveStopGroupState::kUnknown, std::memory_order_release);
  }
  // State changes to Stopping before the generation changes, so a concurrent producer is
  // rejected even during this short invalidation window.
  generation_.fetch_add(1U, std::memory_order_acq_rel);
  stop_initializing_.store(false, std::memory_order_release);
  return true;
}

bool ProtectiveStopCore::reportGroup(
  std::size_t group, ProtectiveStopGroupState group_state) noexcept
{
  const auto count = groupCount();
  if (group >= count || group_state == ProtectiveStopGroupState::kUnknown) {
    return false;
  }
  const auto current = state();
  if (
    stop_initializing_.load(std::memory_order_acquire) ||
    (current != ProtectiveStopState::kStopping && current != ProtectiveStopState::kHeld &&
     current != ProtectiveStopState::kUnconfirmed)) {
    return false;
  }
  groups_[group].store(group_state, std::memory_order_release);
  if (current == ProtectiveStopState::kHeld && group_state != ProtectiveStopGroupState::kHeld) {
    state_.store(ProtectiveStopState::kUnconfirmed, std::memory_order_release);
    return true;
  }
  if (group_state == ProtectiveStopGroupState::kFailed) {
    state_.store(ProtectiveStopState::kUnconfirmed, std::memory_order_release);
    return true;
  }
  if (current == ProtectiveStopState::kStopping && group_state == ProtectiveStopGroupState::kHeld) {
    tryComplete();
  }
  return true;
}

bool ProtectiveStopCore::requestRelease() noexcept
{
  auto expected = ProtectiveStopState::kHeld;
  if (!state_.compare_exchange_strong(
        expected, ProtectiveStopState::kReleasing, std::memory_order_acq_rel,
        std::memory_order_acquire)) {
    return false;
  }
  // The transitional state keeps all producers blocked until the new generation is visible.
  generation_.fetch_add(1U, std::memory_order_acq_rel);
  for (std::size_t index = 0U; index < groupCount(); ++index) {
    groups_[index].store(ProtectiveStopGroupState::kUnknown, std::memory_order_release);
  }
  state_.store(ProtectiveStopState::kNormal, std::memory_order_release);
  return true;
}

ProtectiveStopState ProtectiveStopCore::state() const noexcept
{
  return state_.load(std::memory_order_acquire);
}

ProtectiveStopGroupState ProtectiveStopCore::groupState(std::size_t group) const noexcept
{
  if (group >= groupCount()) {
    return ProtectiveStopGroupState::kUnknown;
  }
  return groups_[group].load(std::memory_order_acquire);
}

std::size_t ProtectiveStopCore::groupCount() const noexcept
{
  return group_count_.load(std::memory_order_acquire);
}

std::uint64_t ProtectiveStopCore::motionGeneration() const noexcept
{
  return generation_.load(std::memory_order_acquire);
}

bool ProtectiveStopCore::latched() const noexcept
{
  return state() != ProtectiveStopState::kNormal;
}

bool ProtectiveStopCore::releaseAllowed() const noexcept
{
  return state() == ProtectiveStopState::kHeld;
}

bool ProtectiveStopCore::motionAllowed(std::uint64_t generation) const noexcept
{
  if (
    stop_initializing_.load(std::memory_order_acquire) || state() != ProtectiveStopState::kNormal) {
    return false;
  }
  return generation == motionGeneration();
}

void ProtectiveStopCore::tryComplete() noexcept
{
  if (state() != ProtectiveStopState::kStopping) {
    return;
  }
  for (std::size_t index = 0U; index < groupCount(); ++index) {
    if (groupState(index) != ProtectiveStopGroupState::kHeld) {
      return;
    }
  }
  auto expected = ProtectiveStopState::kStopping;
  (void)state_.compare_exchange_strong(
    expected, ProtectiveStopState::kHeld, std::memory_order_acq_rel, std::memory_order_acquire);
}

}  // namespace ctrl_enable_manager
