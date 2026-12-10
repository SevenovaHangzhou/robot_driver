#include "ctrl_rolling_trajectory/stop_profile.hpp"

#include <algorithm>
#include <cmath>

namespace ctrl_rolling_trajectory
{
namespace
{

// Same tolerance as the executable reference (stop_profile_ref.py).
constexpr double kStretchTolerance = 1.0e-12;

bool brakingFrame(
  double v0, double a0, double jerk, double & sigma, double & v, double & a) noexcept
{
  if (!std::isfinite(v0) || !std::isfinite(a0) || !std::isfinite(jerk) || jerk <= 0.0) {
    return false;
  }
  // The velocity reached if acceleration is ramped to zero at full jerk decides the direction.
  const double v_ramp = v0 + a0 * std::abs(a0) / (2.0 * jerk);
  sigma = v_ramp < 0.0 ? -1.0 : 1.0;
  v = sigma * v0;
  a = sigma * a0;
  return std::isfinite(v_ramp) && std::isfinite(v) && std::isfinite(a);
}

}  // namespace

bool minimumTime(
  double v0, double a0, double deceleration, double jerk, StopProfile & profile) noexcept
{
  double sigma = 1.0;
  double v = 0.0;
  double a = 0.0;
  if (
    !std::isfinite(deceleration) || deceleration <= 0.0 ||
    !brakingFrame(v0, a0, jerk, sigma, v, a) ||
    std::abs(a0) > deceleration * (1.0 + kStretchTolerance)) {
    return false;
  }

  const double cruise = v + a * a / (2.0 * jerk) - deceleration * deceleration / jerk;
  double peak = 0.0;
  double t2 = 0.0;
  if (cruise >= 0.0) {
    peak = deceleration;
    t2 = cruise / deceleration;
  } else {
    peak = std::sqrt(std::max(jerk * v + 0.5 * a * a, 0.0));
    t2 = 0.0;
  }
  const double t1 = (a + peak) / jerk;
  const double t3 = peak / jerk;
  if (
    !std::isfinite(peak) || !std::isfinite(t1) || !std::isfinite(t2) || !std::isfinite(t3) ||
    peak < 0.0 || t1 < 0.0 || t2 < 0.0 || t3 < 0.0) {
    return false;
  }
  profile = StopProfile{sigma, -jerk, peak, t1, t2, t3, jerk};
  return true;
}

bool stretched(
  double v0, double a0, double deceleration, double jerk, double duration,
  StopProfile & profile) noexcept
{
  if (!std::isfinite(duration) || duration < 0.0) {
    return false;
  }
  StopProfile own;
  if (!minimumTime(v0, a0, deceleration, jerk, own)) {
    return false;
  }
  if (duration <= own.duration() * (1.0 + kStretchTolerance)) {
    profile = own;
    return true;
  }

  double sigma = 1.0;
  double v = 0.0;
  double a = 0.0;
  if (!brakingFrame(v0, a0, jerk, sigma, v, a)) {
    return false;
  }
  if (v == 0.0 && a == 0.0) {
    profile = StopProfile{sigma, -jerk, 0.0, 0.0, duration, 0.0, jerk};
    return true;
  }

  // Case A: phase 1 lowers acceleration. The smaller root keeps t2 >= 0.
  const double b = jerk * duration - a;
  const double c = jerk * v + 0.5 * a * a;
  double discriminant = b * b - 4.0 * c;
  if (discriminant < 0.0 && discriminant > -kStretchTolerance * b * b) {
    discriminant = 0.0;
  }
  if (discriminant >= 0.0) {
    const double peak = (b - std::sqrt(discriminant)) / 2.0;
    const double t1 = (a + peak) / jerk;
    const double t2 = duration - t1 - peak / jerk;
    if (
      peak >= -a - kStretchTolerance && t2 >= -kStretchTolerance &&
      peak <= deceleration * (1.0 + kStretchTolerance)) {
      profile =
        StopProfile{sigma, -jerk, peak, std::max(t1, 0.0), std::max(t2, 0.0), peak / jerk, jerk};
      return true;
    }
  }

  // Case B: currently braking harder than needed; phase 1 raises acceleration.
  const double hold = duration + a / jerk;
  if (hold > 0.0) {
    const double v_ramp = v - a * a / (2.0 * jerk);
    const double peak = v_ramp / hold;
    const double t1 = -(a + peak) / jerk;
    const double t2 = duration - t1 - peak / jerk;
    if (peak >= 0.0 && peak < -a && t1 >= 0.0 && t2 >= -kStretchTolerance) {
      profile = StopProfile{sigma, jerk, peak, t1, std::max(t2, 0.0), peak / jerk, jerk};
      return true;
    }
  }
  return false;
}

bool sample(
  const StopProfile & profile, double p0, double v0, double a0, double t, double & position,
  double & velocity, double & acceleration) noexcept
{
  if (
    !std::isfinite(p0) || !std::isfinite(v0) || !std::isfinite(a0) || !std::isfinite(t) ||
    !std::isfinite(profile.sigma) || !std::isfinite(profile.jerk1) ||
    !std::isfinite(profile.peak) || !std::isfinite(profile.t1) || !std::isfinite(profile.t2) ||
    !std::isfinite(profile.t3) || !std::isfinite(profile.jerk) || profile.jerk <= 0.0) {
    return false;
  }

  double frame_position = 0.0;
  double v = profile.sigma * v0;
  double a = profile.sigma * a0;
  double remaining = std::max(t, 0.0);
  const double durations[3] = {profile.t1, profile.t2, profile.t3};
  const double jerks[3] = {profile.jerk1, 0.0, profile.jerk};
  for (int index = 0; index < 3; ++index) {
    const double dt = std::min(remaining, durations[index]);
    frame_position += v * dt + a * dt * dt / 2.0 + jerks[index] * dt * dt * dt / 6.0;
    v += a * dt + jerks[index] * dt * dt / 2.0;
    a += jerks[index] * dt;
    remaining -= dt;
    if (remaining <= 0.0) {
      break;
    }
  }
  if (t >= profile.duration()) {
    v = 0.0;
    a = 0.0;
  }
  position = p0 + profile.sigma * frame_position;
  velocity = profile.sigma * v;
  acceleration = profile.sigma * a;
  return std::isfinite(position) && std::isfinite(velocity) && std::isfinite(acceleration);
}

bool groupStop(
  const StopAxis * axes, std::size_t count, StopProfile * profiles, double * arm_duration) noexcept
{
  if (axes == nullptr || profiles == nullptr || count == 0U) {
    return false;
  }
  double common = 0.0;
  for (std::size_t index = 0; index < count; ++index) {
    if (!minimumTime(
          axes[index].velocity, axes[index].acceleration, axes[index].deceleration,
          axes[index].jerk, profiles[index])) {
      return false;
    }
    if (!axes[index].lift) {
      common = std::max(common, profiles[index].duration());
    }
  }
  for (std::size_t index = 0; index < count; ++index) {
    if (
      !axes[index].lift && !stretched(
                             axes[index].velocity, axes[index].acceleration,
                             axes[index].deceleration, axes[index].jerk, common, profiles[index])) {
      return false;
    }
  }
  if (arm_duration != nullptr) {
    *arm_duration = common;
  }
  return true;
}

}  // namespace ctrl_rolling_trajectory
