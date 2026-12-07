#include "ctrl_swerve/trajectory_executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
double seconds(std::int64_t end, std::int64_t begin) noexcept
{
  return static_cast<double>(static_cast<long double>(end) - begin) * 1e-9;
}
bool same(double a, double b) noexcept
{
  return std::isfinite(a) && std::isfinite(b) &&
    std::abs(a - b) <= 512.0 * std::numeric_limits<double>::epsilon() *
    std::max({1.0, std::abs(a), std::abs(b)});
}
}  // namespace
TrajectoryExecutor::TrajectoryExecutor(
  const Geometry & geometry, const Limits & limits, double update_margin_s)
: geometry_(geometry), limits_(limits), update_margin_s_(update_margin_s) {}
TrajectoryExecutor::~TrajectoryExecutor() { deactivate(); }

void TrajectoryExecutor::activate(const std::array<double, 4> & angles)
{
  deactivate();
  state_ = {};
  state_.epoch = epoch_.load();
  state_.reference.steering_angle = angles;
  state_.reference_valid = true;
  active_ = staged_ = -1;
  previous_ns_ = 0;
  pending_stop_epoch_.store(0);
  inflight_.store(0);
  for (auto & slot : slots_) { slot.state.store(free_slot); }
  running_.store(true);
  worker_ = std::thread(&TrajectoryExecutor::work, this);
}
void TrajectoryExecutor::deactivate()
{
  running_.store(false, std::memory_order_release);
  if (worker_.joinable()) { worker_.join(); }
  epoch_.fetch_add(1, std::memory_order_acq_rel);
}
std::uint64_t TrajectoryExecutor::inflight_sequence() const noexcept
{
  return inflight_.load(std::memory_order_acquire);
}

bool TrajectoryExecutor::submit(const TrajectoryCommand & command)
{
  if (!running_.load(std::memory_order_acquire) || command.epoch != epoch() ||
    command.sequence == 0 || command.start_ns <= 0 || command.deadline_ns <= command.start_ns)
  {
    return false;
  }
  std::uint64_t none = 0;
  if (!inflight_.compare_exchange_strong(none, command.sequence)) { return false; }
  for (auto & slot : slots_) {
    unsigned expected = free_slot;
    if (slot.state.compare_exchange_strong(expected, writing, std::memory_order_acq_rel)) {
      slot.command = command;
      slot.state.store(requested, std::memory_order_release);
      return true;
    }
  }
  inflight_.store(0, std::memory_order_release);
  return false;
}
void TrajectoryExecutor::request_stop(std::uint64_t epoch, std::uint64_t sequence) noexcept
{
  (void)sequence;  // Exact receipt identity belongs to the serialized transport.
  auto pending = pending_stop_epoch_.load(std::memory_order_relaxed);
  while (pending < epoch && !pending_stop_epoch_.compare_exchange_weak(
      pending, epoch, std::memory_order_release, std::memory_order_relaxed)) {}
}
void TrajectoryExecutor::work()
{
  while (running_.load(std::memory_order_acquire)) {
    for (auto & slot : slots_) {
      unsigned expected = requested;
      if (!slot.state.compare_exchange_strong(expected, calculating, std::memory_order_acq_rel)) {
        continue;
      }
      slot.admission = slot.command.epoch == epoch() ?
        admit_trajectory(geometry_, slot.command.request, limits_, slot.trajectory) :
        BuildStatus::invalid_input;
      slot.state.store(completed, std::memory_order_release);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}
void TrajectoryExecutor::release_staged() noexcept
{
  if (staged_ >= 0) {
    slots_[static_cast<std::size_t>(staged_)].state.store(free_slot, std::memory_order_release);
    staged_ = -1;
  }
  state_.staged_sequence = 0;
  state_.staged_start_ns = state_.staged_deadline_ns = 0;
  state_.staged_start_ros_ns = state_.staged_deadline_ros_ns = 0;
}
// Same seam rule as admission: body jerk may step, steering acceleration may not.
bool TrajectoryExecutor::continuous(const Sample & first, const Sample & next) const noexcept
{
  for (std::size_t i = 0; i < 3; ++i) {
    if (!same(first.velocity[i], next.velocity[i]) ||
      !same(first.acceleration[i], next.acceleration[i]))
    { return false; }
  }
  for (std::size_t i = 0; i < 4; ++i) {
    if (!same(first.steering_angle[i], next.steering_angle[i]) ||
      !same(first.steering_rate[i], next.steering_rate[i]) ||
      !same(first.steering_acceleration[i], next.steering_acceleration[i]) ||
      !same(first.wheel_speed[i], next.wheel_speed[i])) { return false; }
  }
  return true;
}
bool TrajectoryExecutor::start_stop(std::int64_t now_ns) noexcept
{
  if (active_ < 0) { state_.phase = ExecutionPhase::holding; return true; }
  const auto & slot = slots_[static_cast<std::size_t>(active_)];
  const double phase = seconds(now_ns, slot.command.start_ns);
  const auto stopping = begin_trajectory_stop(slot.trajectory, phase, limits_);
  if (!stopping.stop) { return false; }
  stop_ = *stopping.stop;
  stop_started_ns_ = now_ns;
  state_.phase = ExecutionPhase::stopping;
  return true;
}
void TrajectoryExecutor::invalidate(RejectReason reason, std::int64_t now_ns, bool fault) noexcept
{
  release_staged();
  state_.epoch = epoch_.fetch_add(1, std::memory_order_acq_rel) + 1;
  state_.last_consumed_sequence = 0;
  state_.stop_reason = reason;
  if (fault) {
    state_.phase = ExecutionPhase::fault;
    state_.reference_valid = false;
  } else if (state_.phase != ExecutionPhase::stopping && !start_stop(now_ns)) {
    state_.phase = ExecutionPhase::fault;
    state_.reference_valid = false;
  }
}
const ExecutorState & TrajectoryExecutor::step(
  std::int64_t now_ns, bool healthy, bool clock_valid, bool measured_stopped) noexcept
{
  if ((!healthy || (previous_ns_ != 0 && now_ns < previous_ns_)) &&
    state_.phase != ExecutionPhase::fault)
  { invalidate(RejectReason::fault, now_ns, true); }
  previous_ns_ = now_ns;
  if (!clock_valid && (state_.phase == ExecutionPhase::track || staged_ >= 0)) {
    invalidate(RejectReason::clock_jump, now_ns, false);
  }
  const auto stop_epoch = pending_stop_epoch_.exchange(0, std::memory_order_acq_rel);
  if (stop_epoch != 0 && stop_epoch == state_.epoch) {
    state_.last_epoch = state_.epoch;
    state_.last_sequence = 0;
    state_.result = CommandResult::stopped;
    state_.reason = RejectReason::none;
    if (state_.phase != ExecutionPhase::fault) {
      invalidate(RejectReason::stop_requested, now_ns, false);
    }
  }
  for (std::size_t i = 0; i < slots_.size(); ++i) {
    auto & slot = slots_[i];
    if (slot.state.load(std::memory_order_acquire) != completed) { continue; }
    // completed ownership stays RT until it becomes active/staged or is released.
    slot.state.store(active_slot, std::memory_order_release);
    inflight_.store(0, std::memory_order_release);
    const auto & command = slot.command;
    RejectReason reason = RejectReason::none;
    if (command.epoch != state_.epoch) { reason = RejectReason::epoch; }
    else if (command.sequence <= state_.last_consumed_sequence) { reason = RejectReason::sequence; }
    else if (!healthy || state_.phase == ExecutionPhase::fault ||
      state_.phase == ExecutionPhase::stopping ||
      (state_.phase == ExecutionPhase::holding && !measured_stopped))
    { reason = RejectReason::not_ready; }
    else if (!clock_valid) { reason = RejectReason::clock_jump; }
    else if (staged_ >= 0) { reason = RejectReason::busy; }
    else if (command.start_ns <= now_ns) { reason = RejectReason::late; }
    else if (command.base_sequence != state_.active_sequence) { reason = RejectReason::base_changed; }
    else if (slot.admission != BuildStatus::ready) {
      reason = slot.admission == BuildStatus::outside_stop_domain ? RejectReason::stop_reserve :
        (slot.admission == BuildStatus::steering_limit ||
        slot.admission == BuildStatus::dynamic_limit) ? RejectReason::limit : RejectReason::geometry;
    }
    if (command.epoch == state_.epoch) {
      state_.last_consumed_sequence = std::max(state_.last_consumed_sequence, command.sequence);
    }
    if (reason == RejectReason::none) {
      Sample prior = state_.reference;
      Sample first;
      if (active_ >= 0) {
        const auto & old = slots_[static_cast<std::size_t>(active_)];
        const double phase = seconds(command.start_ns, old.command.start_ns);
        if (seconds(old.command.deadline_ns, command.start_ns) <= update_margin_s_ ||
          phase + update_margin_s_ >= old.trajectory.track_end_s ||
          !sample_trajectory(old.trajectory, Phase{phase}, prior))
        { reason = RejectReason::late; }
      }
      if (reason == RejectReason::none &&
        (!sample_trajectory(slot.trajectory, Phase{0.0}, first) || !continuous(prior, first)))
      { reason = RejectReason::continuity; }
    }
    // Cancellation of an old epoch must not overwrite the stop/new-epoch decision.
    if (command.epoch == state_.epoch) {
      state_.last_epoch = command.epoch;
      state_.last_sequence = command.sequence;
      state_.reason = reason;
      state_.result = reason == RejectReason::none ? CommandResult::staged : CommandResult::rejected;
    }
    if (reason == RejectReason::none) {
      staged_ = static_cast<int>(i);
      state_.staged_sequence = command.sequence;
      state_.staged_start_ns = command.start_ns;
      state_.staged_deadline_ns = command.deadline_ns;
      state_.staged_start_ros_ns = command.original_start_ros_ns;
      state_.staged_deadline_ros_ns = command.original_deadline_ros_ns;
    } else { slot.state.store(free_slot, std::memory_order_release); }
  }
  if (staged_ >= 0) {
    auto & slot = slots_[static_cast<std::size_t>(staged_)];
    if (now_ns >= slot.command.start_ns) {
      if (slot.command.base_sequence != state_.active_sequence ||
        now_ns >= slot.command.deadline_ns || state_.phase == ExecutionPhase::stopping ||
        state_.phase == ExecutionPhase::fault ||
        (state_.phase == ExecutionPhase::holding && !measured_stopped))
      {
        if (state_.last_epoch == slot.command.epoch &&
          state_.last_sequence <= slot.command.sequence)
        {
          state_.last_sequence = slot.command.sequence;
          state_.result = CommandResult::canceled;
          state_.reason = now_ns >= slot.command.deadline_ns ?
            RejectReason::expired : RejectReason::base_changed;
        }
        release_staged();
      }
      else {
        if (active_ >= 0) {
          slots_[static_cast<std::size_t>(active_)].state.store(free_slot, std::memory_order_release);
        }
        active_ = staged_;
        staged_ = -1;
        state_.staged_sequence = 0;
        state_.staged_start_ns = state_.staged_deadline_ns = 0;
        state_.staged_start_ros_ns = state_.staged_deadline_ros_ns = 0;
        state_.active_epoch = slot.command.epoch;
        state_.active_sequence = slot.command.sequence;
        state_.active_start_ns = slot.command.start_ns;
        state_.active_deadline_ns = slot.command.deadline_ns;
        state_.active_start_ros_ns = slot.command.original_start_ros_ns;
        state_.active_deadline_ros_ns = slot.command.original_deadline_ros_ns;
        state_.phase = ExecutionPhase::track;
        state_.stop_reason = RejectReason::none;
        if (state_.last_epoch == slot.command.epoch &&
          state_.last_sequence <= slot.command.sequence)
        {
          state_.last_sequence = slot.command.sequence;
          state_.result = CommandResult::activated;
          state_.reason = RejectReason::none;
        }
      }
    }
  }
  state_.track_remaining_s = state_.authorization_remaining_s = 0.0;
  if (state_.phase == ExecutionPhase::track && active_ >= 0) {
    const auto & slot = slots_[static_cast<std::size_t>(active_)];
    const double phase = seconds(now_ns, slot.command.start_ns);
    if (seconds(slot.command.deadline_ns, now_ns) <= update_margin_s_ ||
      phase + update_margin_s_ >= slot.trajectory.track_end_s)
    {
      invalidate(seconds(slot.command.deadline_ns, now_ns) <= update_margin_s_ ?
        RejectReason::expired : RejectReason::track_end,
        now_ns, false);
    } else {
      state_.motion = Phase{phase};
      state_.reference_valid = sample_trajectory(slot.trajectory, state_.motion, state_.reference);
      state_.track_remaining_s = slot.trajectory.track_end_s - phase;
      state_.authorization_remaining_s = seconds(slot.command.deadline_ns, now_ns);
    }
  }
  if (state_.phase == ExecutionPhase::stopping && active_ >= 0) {
    const double elapsed = seconds(now_ns, stop_started_ns_);
    const auto phase = evaluate_stop(stop_, elapsed);
    state_.reference_valid = phase && sample_trajectory(
      slots_[static_cast<std::size_t>(active_)].trajectory, *phase, state_.reference);
    if (phase) { state_.motion = *phase; }
    if (state_.reference_valid && elapsed >= stop_.duration_s) {
      slots_[static_cast<std::size_t>(active_)].state.store(free_slot, std::memory_order_release);
      active_ = -1;
      state_.active_sequence = state_.active_epoch = 0;
      state_.active_start_ns = state_.active_deadline_ns = 0;
      state_.active_start_ros_ns = state_.active_deadline_ros_ns = 0;
      state_.phase = ExecutionPhase::holding;
    }
  }
  if (!state_.reference_valid && state_.phase != ExecutionPhase::fault) {
    invalidate(RejectReason::fault, now_ns, true);
  }
  return state_;
}
}  // namespace ctrl_swerve::coordinated
