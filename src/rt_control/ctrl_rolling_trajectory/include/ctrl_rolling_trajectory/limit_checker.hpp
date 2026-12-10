#ifndef CTRL_ROLLING_TRAJECTORY__LIMIT_CHECKER_HPP_
#define CTRL_ROLLING_TRAJECTORY__LIMIT_CHECKER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "ctrl_rolling_trajectory/cubic_hermite.hpp"
#include "ctrl_rolling_trajectory/rolling_types.hpp"

namespace ctrl_rolling_trajectory
{

struct AxisEnvelope
{
  double position_lower{0.0};
  double position_upper{0.0};
  double velocity_positive{0.0};
  double velocity_negative{0.0};
  double acceleration_positive{0.0};
  double acceleration_negative{0.0};
  double stop_acceleration_positive{0.0};
  double stop_acceleration_negative{0.0};
  double position_margin_lower{0.0};
  double position_margin_upper{0.0};
};

struct DynamicEnvelope
{
  std::array<AxisEnvelope, kAxisCount> axes{};
};

struct SegmentExtrema
{
  std::array<ScalarKinematicExtrema, kAxisCount> axes{};
};

struct SegmentCheckResult
{
  RejectCode code{RejectCode::kNone};
  std::size_t axis{kAxisCount};
};

struct StoppingEnvelope
{
  double duration_seconds{0.0};
  std::array<double, kAxisCount> lower_positions{};
  std::array<double, kAxisCount> upper_positions{};
};

// Round a max(abs(v)/directional_deceleration) duration outward. Generation and
// continuous admission use this same bound; acceleration/position checks remain strict.
bool conservativeStopDuration(double minimum_seconds, double & duration_seconds) noexcept;

class LimitChecker
{
public:
  bool configure(const DynamicEnvelope & envelope) noexcept;
  [[nodiscard]] bool configured() const noexcept;
  [[nodiscard]] const DynamicEnvelope & envelope() const noexcept;

  SegmentCheckResult checkSegment(
    const JointPoint & start, const JointPoint & end, SegmentExtrema & extrema) const noexcept;
  SegmentCheckResult checkStoppingViability(
    const SegmentExtrema & extrema, StoppingEnvelope & stopping_envelope) const noexcept;

private:
  DynamicEnvelope envelope_{};
  bool configured_{false};
};

// Round duration upward when division would produce an acceleration above the limit.
double stoppingDurationSeconds(double speed, double deceleration) noexcept;

RejectCode checkSpliceContinuity(
  const JointPoint & expected, const JointPoint & replacement,
  const std::array<double, kAxisCount> & position_tolerance,
  const std::array<double, kAxisCount> & velocity_tolerance) noexcept;

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__LIMIT_CHECKER_HPP_
