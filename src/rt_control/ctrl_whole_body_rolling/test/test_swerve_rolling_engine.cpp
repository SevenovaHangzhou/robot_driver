#include <gtest/gtest.h>

#include "ctrl_whole_body_rolling/swerve_rolling_engine.hpp"

namespace ctrl_whole_body_rolling
{
namespace
{
ctrl_swerve::coordinated::Limits limits()
{
  ctrl_swerve::coordinated::Limits value{};
  value.linear_speed = value.angular_speed = 2.0;
  value.linear_acceleration = value.angular_acceleration = 2.0;
  value.equivalent_jerk = value.braking_jerk = 8.0;
  value.linear_deceleration = 2.0;
  value.centripetal_acceleration = 10.0;
  for (auto & module : value.modules) {
    module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};
  }
  return value;
}

ctrl_swerve::ChassisTrajectoryImage image()
{
  ctrl_swerve::coordinated::Geometry geometry{};
  geometry.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : geometry.steering) {
    angle = {-4.0, 4.0, 0.0, 0.0};
  }
  ctrl_swerve::coordinated::TrajectoryRequest request{};
  request.count = ctrl_swerve::coordinated::kMaximumTrajectorySegments;
  request.track_end_s = 30.0;
  for (auto & segment : request.segments) {
    segment.duration_s = 2.0;
    segment.velocity_coefficients[0][0] = 0.2;
  }
  ctrl_swerve::coordinated::Trajectory trajectory{};
  if (
    ctrl_swerve::coordinated::admit_trajectory(geometry, request, limits(), trajectory) !=
    ctrl_swerve::coordinated::BuildStatus::ready) {
    return {};
  }
  ctrl_swerve::ChassisTrajectoryImage value{};
  value.epoch = 1U;
  value.generation = 1U;
  value.base_revision = 0U;
  value.sequence = 1U;
  value.replace_from_ns = 100'000'000;
  value.clock_anchor_ros_ns = 0;
  value.clock_anchor_steady_ns = 1'000'000'000;
  if (
    ctrl_swerve::coordinated::splice(
      {}, 0, {value.replace_from_ns, 1U}, trajectory, value.timeline) !=
    ctrl_swerve::coordinated::SpliceStatus::ready) {
    return {};
  }
  return value;
}
}  // namespace

TEST(SwerveRollingEngineTest, ReusesExecutorTrackAndStopSemantics)
{
  SwerveRollingEngine engine(limits(), 0.002);
  engine.reset(1U, {0.0, 0.0, 0.0, 0.0});
  ASSERT_TRUE(engine.install(image()));
  EXPECT_TRUE(engine.step({1'000'000'000U, true}));
  EXPECT_EQ(engine.status().phase, ctrl_swerve::ChassisTrajectoryState::holding);
  EXPECT_TRUE(engine.step({1'100'000'000U, true}));
  EXPECT_EQ(engine.status().phase, ctrl_swerve::ChassisTrajectoryState::track);
  EXPECT_TRUE(engine.status().reference_valid);
  engine.request_stop();
  EXPECT_TRUE(engine.step({1'101'000'000U, true}));
  EXPECT_TRUE(
    engine.status().phase == ctrl_swerve::ChassisTrajectoryState::stopping ||
    engine.status().phase == ctrl_swerve::ChassisTrajectoryState::holding);
}

}  // namespace ctrl_whole_body_rolling
