#ifndef CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_
#define CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_

#include <cstdint>
#include <limits>
#include <type_traits>

#include "ctrl_swerve/coordinated_trajectory.hpp"

namespace ctrl_swerve
{
// Transport value only. The executor never retains a pointer into the exchange.
struct ChassisTrajectoryImage
{
  std::uint64_t epoch{0};
  std::uint64_t generation{0};
  std::uint64_t base_revision{};
  std::uint64_t sequence{};
  std::int64_t replace_from_ns{};
  std::int64_t clock_anchor_ros_ns{0};
  std::int64_t clock_anchor_steady_ns{0};
  coordinated::Timeline timeline{};
};

inline bool plan_time_from_steady(
  std::int64_t ros_anchor, std::int64_t steady_anchor, std::int64_t steady_now,
  std::int64_t & plan_now) noexcept
{
  if (ros_anchor < 0 || steady_anchor < 0 || steady_now < 0) {
    return false;
  }
  const std::int64_t delta =
    steady_now >= steady_anchor ? steady_now - steady_anchor : -(steady_anchor - steady_now);
  if (
    (delta > 0 && ros_anchor > std::numeric_limits<std::int64_t>::max() - delta) ||
    (delta < 0 && ros_anchor < std::numeric_limits<std::int64_t>::min() - delta)) {
    return false;
  }
  plan_now = ros_anchor + delta;
  return true;
}

// Copyability alone does not prove absence of pointers; the nested source layout is
// also audited and the lifetime tests overwrite every transport slot after admission.
static_assert(std::is_trivially_copyable_v<coordinated::Trajectory>);
static_assert(std::is_standard_layout_v<coordinated::Trajectory>);
static_assert(std::is_trivially_copyable_v<ChassisTrajectoryImage>);
static_assert(std::is_standard_layout_v<ChassisTrajectoryImage>);
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_
