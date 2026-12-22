#include <gtest/gtest.h>

#include "rclcpp/rclcpp.hpp"
#include "ctrl_rolling_trajectory/rolling_trajectory_admission.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{
RollingAdmissionConfiguration config()
{
  RollingAdmissionConfiguration value{};
  value.buffer.capacity = 64U;
  value.buffer.max_horizon_ns = 600'000'000U;
  value.replace_lead_ns = 4'000'000U;
  value.buffer.splice_position_tolerance.fill(0.05);
  value.buffer.splice_velocity_tolerance.fill(0.1);
  for (auto & axis : value.envelope.axes) {
    axis.position_lower = -10.0;
    axis.position_upper = 10.0;
    axis.velocity_positive = 10.0;
    axis.velocity_negative = 10.0;
    axis.acceleration_positive = 100.0;
    axis.acceleration_negative = 100.0;
    axis.stop_acceleration_positive = 100.0;
    axis.stop_acceleration_negative = 100.0;
  }
  return value;
}

robot_motion_interfaces::msg::RollingJointTargetBatch batch(
  std::uint32_t epoch, std::uint64_t sequence, bool final)
{
  robot_motion_interfaces::msg::RollingJointTargetBatch value{};
  value.epoch = epoch;
  value.sequence = sequence;
  value.replace_from = rclcpp::Time(1'000'000'000LL, RCL_SYSTEM_TIME);
  value.final = final;
  value.points.resize(2U);
  value.points[1].time_from_start = rclcpp::Duration::from_seconds(0.5);
  for (auto & point : value.points) {
    point.positions.fill(0.0);
    point.velocities.fill(0.0);
  }
  value.points[1].positions.fill(0.1);
  return value;
}
}  // namespace

TEST(RollingTrajectoryAdmissionTest, ConvertsAndAcceptsTheFirstBatch)
{
  RollingTrajectoryAdmission admission;
  ASSERT_TRUE(admission.configure(config()));
  ASSERT_TRUE(admission.reset({}));
  const auto result = admission.accept(batch(1U, 1U, true), 900'000'000LL, 900'000'000U, 1U);
  EXPECT_TRUE(result.accepted);
  EXPECT_EQ(result.image.point_count, 2U);
  EXPECT_EQ(result.image.points[1].time_ns, 500'000'000U);
}

TEST(RollingTrajectoryAdmissionTest, ConsumesRejectedSequenceAndRejectsReuse)
{
  RollingTrajectoryAdmission admission;
  ASSERT_TRUE(admission.configure(config()));
  ASSERT_TRUE(admission.reset({}));
  auto first = batch(1U, 1U, true);
  first.replace_from = rclcpp::Time(900'000'000LL, RCL_SYSTEM_TIME);
  EXPECT_FALSE(admission.accept(first, 900'000'000LL, 900'000'000U, 1U).accepted);
  EXPECT_FALSE(admission.accept(batch(1U, 1U, true), 900'000'000LL, 900'000'000U, 1U).accepted);
}

}  // namespace ctrl_rolling_trajectory
