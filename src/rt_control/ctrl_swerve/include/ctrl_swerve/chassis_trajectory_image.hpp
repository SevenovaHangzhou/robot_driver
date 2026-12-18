#ifndef CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_
#define CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_

#include <cstdint>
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
  coordinated::Timeline timeline{};
};

// Copyability alone does not prove absence of pointers; the nested source layout is
// also audited and the lifetime tests overwrite every transport slot after admission.
static_assert(std::is_trivially_copyable_v<coordinated::Trajectory>);
static_assert(std::is_standard_layout_v<coordinated::Trajectory>);
static_assert(std::is_trivially_copyable_v<ChassisTrajectoryImage>);
static_assert(std::is_standard_layout_v<ChassisTrajectoryImage>);
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__CHASSIS_TRAJECTORY_IMAGE_HPP_
