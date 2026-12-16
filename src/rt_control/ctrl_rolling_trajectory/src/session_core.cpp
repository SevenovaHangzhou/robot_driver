#include "ctrl_rolling_trajectory/session_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace ctrl_rolling_trajectory
{
namespace
{

bool durationToNanoseconds(double duration_seconds, std::uint64_t & duration_ns) noexcept
{
  if (!std::isfinite(duration_seconds) || duration_seconds < 0.0) {
    return false;
  }
  const long double nanoseconds = std::ceil(static_cast<long double>(duration_seconds) * 1.0e9L);
  if (
    nanoseconds < 0.0L ||
    nanoseconds > static_cast<long double>(std::numeric_limits<std::uint64_t>::max())) {
    return false;
  }
  duration_ns = static_cast<std::uint64_t>(nanoseconds);
  return true;
}

StopReason checkAxis(
  const StopAxis & start, const StopProfile & profile, const AxisEnvelope & limits,
  double & terminal) noexcept
{
  const double lower = limits.position_lower + limits.position_margin_lower;
  const double upper = limits.position_upper - limits.position_margin_upper;
  const auto inSpeedRange = [&limits](double v) {
    return v >= -limits.velocity_negative && v <= limits.velocity_positive;
  };
  if (start.position < lower || start.position > upper) {
    return StopReason::kPositionGuard;
  }
  if (!inSpeedRange(start.velocity)) {
    return StopReason::kVelocityGuard;
  }
  double velocity = 0.0, acceleration = 0.0;
  const auto evaluate = [&](double t, double & position) {
    return ctrl_rolling_trajectory::sample(
      profile, start.position, start.velocity, start.acceleration, t, position, velocity,
      acceleration);
  };
  if (!evaluate(profile.duration(), terminal)) {
    return StopReason::kInternalInvariant;
  }
  if (terminal < lower || terminal > upper) {
    return StopReason::kPositionGuard;
  }

  // In the braking frame, acceleration is nonpositive after phase 1 and velocity
  // decreases to zero. Only an initially positive acceleration can produce a
  // speed peak or a reversal before that monotone tail (also for stretched arms).
  const double a = profile.sigma * start.acceleration;
  if (a > 0.0) {
    const double j = -profile.jerk1;
    double position = 0.0;
    if (!(j > 0.0) || !evaluate(a / j, position)) {
      return StopReason::kInternalInvariant;
    }
    if (!inSpeedRange(velocity)) {
      return StopReason::kVelocityGuard;
    }
    const double v = profile.sigma * start.velocity;
    if (v < 0.0) {
      // Earlier zero of v + a*t - j*t²/2; rationalized to avoid cancellation.
      const double root = -2.0 * v / (a + std::sqrt(std::max(0.0, a * a + 2.0 * j * v)));
      if (!evaluate(root, position)) {
        return StopReason::kInternalInvariant;
      }
      if (position < lower || position > upper) {
        return StopReason::kPositionGuard;
      }
    }
  }
  return StopReason::kNone;
}

}  // namespace

bool StopTrajectory::configure(
  const DynamicEnvelope & envelope, const StopEnvelope & stop_envelope) noexcept
{
  if (state_ != StopTrajectoryState::kIdle) {
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (
      !std::isfinite(stop_envelope.deceleration[axis]) || stop_envelope.deceleration[axis] <= 0.0 ||
      !std::isfinite(stop_envelope.jerk[axis]) || stop_envelope.jerk[axis] <= 0.0) {
      return false;
    }
  }
  if (!limit_checker_.configure(envelope)) {
    return false;
  }
  stop_envelope_ = stop_envelope;
  return true;
}

StopReason StopTrajectory::plan(
  const JointPoint & desired, std::array<StopProfile, kAxisCount> & profiles,
  std::array<double, kAxisCount> & terminal_positions, double & duration_seconds,
  std::uint64_t & duration_ns) const noexcept
{
  if (!limit_checker_.configured() || state_ != StopTrajectoryState::kIdle) {
    return StopReason::kInternalInvariant;
  }
  std::array<StopAxis, kAxisCount> axes{};
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (
      !std::isfinite(desired.positions[axis]) || !std::isfinite(desired.velocities[axis]) ||
      !std::isfinite(desired.accelerations[axis])) {
      return StopReason::kInternalInvariant;
    }
    axes[axis] = StopAxis{desired.positions[axis],     desired.velocities[axis],
                          desired.accelerations[axis], stop_envelope_.deceleration[axis],
                          stop_envelope_.jerk[axis],   stop_envelope_.lift[axis]};
  }

  double arm_duration = 0.0;
  if (!groupStop(axes.data(), kAxisCount, profiles.data(), &arm_duration)) {
    return StopReason::kInternalInvariant;
  }
  duration_seconds = arm_duration;
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    duration_seconds = std::max(duration_seconds, profiles[axis].duration());
  }
  if (!durationToNanoseconds(duration_seconds, duration_ns)) {
    return StopReason::kInternalInvariant;
  }

  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    const auto reason = checkAxis(
      axes[axis], profiles[axis], limit_checker_.envelope().axes[axis], terminal_positions[axis]);
    if (reason != StopReason::kNone) {
      return reason;
    }
  }
  return StopReason::kNone;
}

StopReason StopTrajectory::check(const JointPoint & desired) const noexcept
{
  std::array<StopProfile, kAxisCount> profiles{};
  std::array<double, kAxisCount> terminal_positions{};
  double duration_seconds = 0.0;
  std::uint64_t duration_ns = 0U;
  return plan(desired, profiles, terminal_positions, duration_seconds, duration_ns);
}

bool StopTrajectory::begin(const JointPoint & desired) noexcept
{
  std::array<StopProfile, kAxisCount> profiles{};
  std::array<double, kAxisCount> terminal_positions{};
  double duration_seconds = 0.0;
  std::uint64_t duration_ns = 0U;
  if (
    plan(desired, profiles, terminal_positions, duration_seconds, duration_ns) !=
    StopReason::kNone) {
    return false;
  }

  start_ = desired;
  profiles_ = profiles;
  terminal_positions_ = terminal_positions;
  duration_seconds_ = duration_seconds;
  duration_ns_ = duration_ns;
  state_ = duration_seconds == 0.0 ? StopTrajectoryState::kHolding : StopTrajectoryState::kStopping;
  return true;
}

bool StopTrajectory::sample(std::uint64_t elapsed_ns, JointPoint & desired) noexcept
{
  if (state_ == StopTrajectoryState::kIdle) {
    return false;
  }
  if (elapsed_ns > std::numeric_limits<std::uint64_t>::max() - start_.time_ns) {
    return false;
  }

  JointPoint candidate;
  candidate.time_ns = start_.time_ns + elapsed_ns;
  const bool completed = state_ == StopTrajectoryState::kHolding || elapsed_ns >= duration_ns_;
  if (completed) {
    candidate.positions = terminal_positions_;
    candidate.velocities.fill(0.0);
    candidate.accelerations.fill(0.0);
  } else {
    const double elapsed_seconds = static_cast<double>(elapsed_ns) * 1.0e-9;
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      double position = 0.0;
      double velocity = 0.0;
      double acceleration = 0.0;
      if (!ctrl_rolling_trajectory::sample(
            profiles_[axis], start_.positions[axis], start_.velocities[axis],
            start_.accelerations[axis], elapsed_seconds, position, velocity, acceleration)) {
        return false;
      }
      candidate.positions[axis] = position;
      candidate.velocities[axis] = velocity;
      candidate.accelerations[axis] = acceleration;
    }
  }

  desired = candidate;
  if (completed) {
    state_ = StopTrajectoryState::kHolding;
  }
  return true;
}

bool StopTrajectory::configured() const noexcept
{
  return limit_checker_.configured();
}

StopTrajectoryState StopTrajectory::state() const noexcept
{
  return state_;
}

double StopTrajectory::durationSeconds() const noexcept
{
  return duration_seconds_;
}

std::uint64_t StopTrajectory::durationNs() const noexcept
{
  return duration_ns_;
}

const std::array<double, kAxisCount> & StopTrajectory::terminalPositions() const noexcept
{
  return terminal_positions_;
}

}  // namespace ctrl_rolling_trajectory
