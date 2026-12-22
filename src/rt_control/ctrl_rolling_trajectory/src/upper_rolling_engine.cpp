#include "ctrl_rolling_trajectory/upper_rolling_engine.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ctrl_rolling_trajectory/rolling_buffer.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{
bool finite_point(const JointPoint & point) noexcept
{
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    if (
      !std::isfinite(point.positions[i]) || !std::isfinite(point.velocities[i]) ||
      !std::isfinite(point.accelerations[i])) {
      return false;
    }
  }
  return true;
}
}  // namespace

bool UpperRollingEngine::configure(
  const UpperEngineConfiguration & configuration, const DynamicEnvelope & envelope)
{
  configuration_ = configuration;
  envelope_ = envelope;
  stop_envelope_ = {
    configuration.stop_deceleration, configuration.stop_jerk, configuration.stop_lift};
  stop_trajectory_.reset();
  configured_ = configuration.maximum_period_ns && configuration.low_water_guard_ns &&
                configuration.update_timeout_ns >= configuration.maximum_period_ns &&
                stop_trajectory_.configure(envelope_, stop_envelope_);
  return configured_;
}

bool UpperRollingEngine::reset(const JointPoint & anchor) noexcept
{
  if (!configured_ || !finite_point(anchor)) {
    return false;
  }
  desired_ = anchor;
  status_ = {};
  status_.state = SessionState::kHolding;
  status_.reference_valid = true;
  stop_trajectory_.reset();
  staged_ = nullptr;
  owner_count_ = 0;
  last_update_ns_ = last_trajectory_time_ns_ = stop_start_steady_ns_ = origin_steady_ns_ = 0;
  has_image_ = stop_requested_ = tracking_started_ = false;
  return true;
}

bool UpperRollingEngine::stage(const TrajectoryImage & image, std::uint64_t now) noexcept
{
  staged_ = nullptr;
  if (
    !configured_ || status_.fault || status_.state == SessionState::kStopping || stop_requested_ ||
    image.point_count < 2 || image.point_count > kTransportMaxPoints ||
    image.points[0].time_ns >= image.points[image.point_count - 1].time_ns ||
    (has_image_ && image.origin_steady_ns != origin_steady_ns_) ||
    (now && image.origin_steady_ns <= now &&
     image.earliest_changed_ns <= now - image.origin_steady_ns)) {
    return false;
  }
  if (owner_count_ == owners_.size() && owners_.back().start < image.earliest_changed_ns) {
    return false;
  }
  // Borrowed only during one synchronous install. No exchange pointer survives commit/discard.
  staged_ = &image;
  return true;
}

void UpperRollingEngine::commit_staged(std::uint64_t sequence, std::uint64_t now) noexcept
{
  if (!staged_) {
    return;
  }
  if (!has_image_) {
    last_trajectory_time_ns_ = active_start_ns_ = owner_count_ = 0;
    tracking_started_ = false;
    stop_trajectory_.reset();
    status_ = {};
    status_.reference_valid = true;
    status_.state = SessionState::kPriming;
  }
  copyTrajectoryImageEffective(*staged_, image_);
  staged_ = nullptr;
  origin_steady_ns_ = image_.origin_steady_ns;
  last_update_ns_ = now;
  has_image_ = true;
  status_.active_generation = image_.generation;
  // A splice retains every committed handoff preceding the new seam.
  while (owner_count_ && owners_[owner_count_ - 1].start >= image_.earliest_changed_ns) {
    --owner_count_;
  }
  owners_[owner_count_++] = {image_.earliest_changed_ns, sequence ? sequence : image_.generation};
  status_.staged_sequence = owners_[0].sequence;
}

void UpperRollingEngine::discard_staged() noexcept
{
  staged_ = nullptr;
}

void UpperRollingEngine::fail() noexcept
{
  has_image_ = false;
  status_.state = SessionState::kTerminated;
  status_.stop_reason = StopReason::kInternalInvariant;
  status_.fault = true;
  status_.reference_valid = status_.planned_completion = false;
  status_.staged_sequence = 0;
}

bool UpperRollingEngine::begin_stop(StopReason reason, std::uint64_t now) noexcept
{
  if (status_.fault) {
    return false;
  }
  if (status_.state == SessionState::kStopping) {
    return true;
  }
  stop_requested_ = false;
  has_image_ = false;
  status_.staged_sequence = 0;
  if (status_.state == SessionState::kHolding) {
    return true;
  }
  if (!stop_trajectory_.begin(desired_)) {
    fail();
    return false;
  }
  stop_start_steady_ns_ = now;
  status_.state = SessionState::kStopping;
  status_.stop_reason = reason;
  status_.protection_stop = true;
  status_.planned_completion = false;
  return true;
}

bool UpperRollingEngine::stop_now(std::uint64_t now) noexcept
{
  return begin_stop(StopReason::kInternalInvariant, now);
}

bool UpperRollingEngine::step(const UpperEngineTime & time) noexcept
{
  if (!configured_ || status_.fault) {
    return false;
  }
  if (
    !time.valid || !time.period_ns || time.period_ns > configuration_.maximum_period_ns ||
    (has_image_ && time.trajectory_time_ns < last_trajectory_time_ns_)) {
    if (!begin_stop(StopReason::kClockAnomaly, time.steady_now_ns)) {
      return false;
    }
  }
  if (stop_requested_ && !stop_now(time.steady_now_ns)) {
    return false;
  }
  if (status_.state == SessionState::kStopping) {
    if (
      time.steady_now_ns < stop_start_steady_ns_ ||
      !stop_trajectory_.sample(time.steady_now_ns - stop_start_steady_ns_, desired_)) {
      fail();
      return false;
    }
    if (stop_trajectory_.state() == StopTrajectoryState::kHolding) {
      status_.state = SessionState::kHolding;
      status_.active_sequence = 0;
    }
    return true;
  }
  if (!has_image_ || time.steady_now_ns < origin_steady_ns_) {
    return true;
  }
  if (!tracking_started_) {
    tracking_started_ = true;
    last_update_ns_ = time.steady_now_ns;
  }
  if (!image_.final && time.steady_now_ns - last_update_ns_ > configuration_.update_timeout_ns) {
    return begin_stop(StopReason::kUpdateTimeout, time.steady_now_ns);
  }
  const auto end = image_.points[image_.point_count - 1].time_ns;
  const auto t = std::min(time.trajectory_time_ns, end);
  if (!image_.final && end - t < configuration_.low_water_guard_ns) {
    return begin_stop(StopReason::kLowWater, time.steady_now_ns);
  }
  JointPoint next{};
  if (!sampleTrajectoryImage(image_, t, next) || !finite_point(next)) {
    return begin_stop(StopReason::kInternalInvariant, time.steady_now_ns);
  }
  // The same grouped brake used for STOP proves viability of the next output.
  if (!(image_.final && t == end)) {
    stop_trajectory_.reset();
    const bool viable = stop_trajectory_.begin(next);
    stop_trajectory_.reset();
    if (!viable) {
      return begin_stop(StopReason::kPositionGuard, time.steady_now_ns);
    }
  }
  desired_ = next;
  last_trajectory_time_ns_ = t;
  status_.state = SessionState::kRunning;
  std::size_t due = 0;
  while (due < owner_count_ && owners_[due].start <= t) {
    ++due;
  }
  if (due) {
    status_.active_sequence = owners_[due - 1].sequence;
    active_start_ns_ = owners_[due - 1].start;
    std::move(owners_.begin() + due, owners_.begin() + owner_count_, owners_.begin());
    owner_count_ -= due;
  }
  status_.staged_sequence = owner_count_ ? owners_[0].sequence : 0U;
  status_.phase_ns = t - active_start_ns_;
  if (image_.final && t == end) {
    desired_.velocities.fill(0.0);
    desired_.accelerations.fill(0.0);
    status_.state = SessionState::kHolding;
    status_.stop_reason = StopReason::kCompleted;
    status_.planned_completion = true;
    status_.active_sequence = 0;
    has_image_ = false;
  }
  return true;
}
}  // namespace ctrl_rolling_trajectory
