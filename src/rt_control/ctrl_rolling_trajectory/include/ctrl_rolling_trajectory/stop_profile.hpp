#ifndef CTRL_ROLLING_TRAJECTORY__STOP_PROFILE_HPP_
#define CTRL_ROLLING_TRAJECTORY__STOP_PROFILE_HPP_

#include <cstddef>

namespace ctrl_rolling_trajectory
{

// One axis' jerk-limited stop: phase 1 ramps acceleration a0 -> -peak, phase 2 holds -peak,
// phase 3 ramps -peak -> 0. All values are in the braking frame; sigma maps to physical.
struct StopProfile
{
  double sigma{1.0};
  double jerk1{0.0};
  double peak{0.0};
  double t1{0.0};
  double t2{0.0};
  double t3{0.0};
  double jerk{0.0};

  [[nodiscard]] double duration() const noexcept { return t1 + t2 + t3; }
};

// Shortest stop from (v0, a0) with |a| <= deceleration and |j| <= jerk.
// Requires |a0| <= deceleration; false otherwise or for invalid input.
bool minimumTime(
  double v0, double a0, double deceleration, double jerk, StopProfile & profile) noexcept;

// Same limits, stretched to exactly `duration` (>= minimumTime). False if no solution.
bool stretched(
  double v0, double a0, double deceleration, double jerk, double duration,
  StopProfile & profile) noexcept;

// Physical (position, velocity, acceleration) at `t` after the stop starts. Holds the end
// state after duration. False for non-finite input or output.
bool sample(
  const StopProfile & profile, double p0, double v0, double a0, double t, double & position,
  double & velocity, double & acceleration) noexcept;

struct StopAxis
{
  double position{0.0};
  double velocity{0.0};
  double acceleration{0.0};
  double deceleration{0.0};
  double jerk{0.0};
  // Arms share the longest arm stop time; lift axes stop independently.
  bool lift{false};
};

// Fills one profile per axis. Axes with lift=false are stretched to a common duration; lift
// axes keep their own minimum time. `arm_duration` receives that common duration when non-null.
// No allocation; the caller owns both arrays.
bool groupStop(
  const StopAxis * axes, std::size_t count, StopProfile * profiles,
  double * arm_duration = nullptr) noexcept;

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__STOP_PROFILE_HPP_
