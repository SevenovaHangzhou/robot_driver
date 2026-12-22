#include <gtest/gtest.h>

#include "ctrl_whole_body_rolling/whole_body_rolling_execution.hpp"

namespace ctrl_whole_body_rolling
{
namespace
{
ctrl_rolling_trajectory::DynamicEnvelope upper_envelope()
{
  ctrl_rolling_trajectory::DynamicEnvelope value{};
  for (auto & axis : value.axes) {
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

WholeBodyExecutionConfiguration configuration()
{
  WholeBodyExecutionConfiguration value{};
  value.upper.stop_deceleration.fill(10.0);
  value.upper.stop_jerk.fill(100.0);
  value.upper.stop_lift.fill(false);
  value.upper.stop_lift[14] = true;
  value.upper_envelope = upper_envelope();
  value.base_limits.linear_speed = value.base_limits.angular_speed = 2.0;
  value.base_limits.linear_acceleration = value.base_limits.angular_acceleration = 2.0;
  value.base_limits.equivalent_jerk = value.base_limits.braking_jerk = 8.0;
  value.base_limits.linear_deceleration = 2.0;
  value.base_limits.centripetal_acceleration = 10.0;
  for (auto & module : value.base_limits.modules) {
    module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};
  }
  return value;
}

ctrl_rolling_trajectory::TrajectoryImage upper_image()
{
  ctrl_rolling_trajectory::TrajectoryImage value{};
  value.point_count = 2U;
  value.generation = 1U;
  value.final = true;
  value.points[0].time_ns = 0U;
  value.points[1].time_ns = 1'000'000'000U;
  value.points[1].positions.fill(1.0);
  return value;
}

ActivationSession activation()
{
  ActivationSession value{};
  value[0] = 1U;
  return value;
}
}  // namespace

TEST(WholeBodyRollingExecutionTest, InstallsAndStepsAnUpperImageWithBaseHeld)
{
  WholeBodyRollingExecution execution;
  ASSERT_TRUE(execution.configure(configuration()));
  ctrl_rolling_trajectory::JointPoint anchor{};
  ActivationSession activation_session{};
  activation_session[0] = 1U;
  ASSERT_TRUE(execution.reset(activation_session, 1U, 1U, anchor, 1U, {0.0, 0.0, 0.0, 0.0}));

  WholeBodyCandidate candidate{};
  candidate.identity.activation_session = activation();
  candidate.identity.generation = 1U;
  candidate.identity.epoch = 1U;
  candidate.identity.sequence = 1U;
  candidate.upper_present = true;
  candidate.independent = true;
  candidate.base_preserved = true;
  const auto upper = upper_image();
  ASSERT_EQ(execution.install(candidate, &upper, nullptr), InstallResult::accepted);
  ASSERT_TRUE(execution.step({500'000'000U, 1'000'000U, true}, true, true));
  EXPECT_EQ(execution.status().upper.state, ctrl_rolling_trajectory::SessionState::kRunning);
  EXPECT_EQ(execution.status().base.phase, ctrl_swerve::ChassisTrajectoryState::holding);
}

TEST(WholeBodyRollingExecutionTest, FailedCandidateRetainsTheInstalledVersion)
{
  WholeBodyRollingExecution execution;
  ASSERT_TRUE(execution.configure(configuration()));
  ctrl_rolling_trajectory::JointPoint anchor{};
  ASSERT_TRUE(execution.reset(activation(), 1U, 1U, anchor, 1U, {0.0, 0.0, 0.0, 0.0}));

  WholeBodyCandidate first{};
  first.identity = {activation(), 1U, 1U, 1U, 0U};
  first.upper_present = true;
  first.independent = true;
  first.base_preserved = true;
  first.upper_final = true;
  const auto image = upper_image();
  ASSERT_EQ(execution.install(first, &image, nullptr), InstallResult::accepted);
  ASSERT_EQ(execution.status().timeline_revision, 1U);

  WholeBodyCandidate rejected{};
  rejected.identity = {activation(), 1U, 1U, 2U, 1U};
  rejected.upper_present = true;
  rejected.independent = true;
  rejected.base_preserved = true;
  rejected.upper_final = true;
  ctrl_rolling_trajectory::TrajectoryImage empty{};
  EXPECT_EQ(execution.install(rejected, &empty, nullptr), InstallResult::engine_not_ready);
  EXPECT_EQ(execution.status().timeline_revision, 1U);
  ASSERT_TRUE(execution.step({500'000'000U, 1'000'000U, true}, true, true));
  EXPECT_EQ(execution.upper().status().active_generation, 1U);
}

}  // namespace ctrl_whole_body_rolling
