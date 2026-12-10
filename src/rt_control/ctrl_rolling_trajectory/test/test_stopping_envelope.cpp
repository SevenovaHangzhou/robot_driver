#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>

#include "ctrl_rolling_trajectory/session_core.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{

constexpr std::uint64_t kSecondNs = 1'000'000'000U;

DynamicEnvelope makeEnvelope()
{
  DynamicEnvelope envelope;
  for (AxisEnvelope & axis : envelope.axes) {
    axis.position_lower = -100.0;
    axis.position_upper = 100.0;
    axis.velocity_positive = 20.0;
    axis.velocity_negative = 20.0;
    axis.acceleration_positive = 40.0;
    axis.acceleration_negative = 40.0;
    axis.stop_acceleration_positive = 2.0;
    axis.stop_acceleration_negative = 3.0;
    axis.position_margin_lower = 0.0;
    axis.position_margin_upper = 0.0;
  }
  return envelope;
}

StopEnvelope makeStopEnvelope()
{
  StopEnvelope envelope;
  envelope.deceleration.fill(2.0);
  envelope.jerk.fill(20.0);
  envelope.lift.fill(false);
  envelope.lift[14] = true;
  return envelope;
}

JointPoint makePoint(double position, double velocity)
{
  JointPoint point;
  point.positions.fill(position);
  point.velocities.fill(velocity);
  point.accelerations.fill(0.0);
  return point;
}

TEST(StopTrajectory, ZeroVelocityHoldsAtTheStart)
{
  StopTrajectory trajectory;
  ASSERT_TRUE(trajectory.configure(makeEnvelope(), makeStopEnvelope()));
  const JointPoint desired = makePoint(1.25, 0.0);
  ASSERT_TRUE(trajectory.begin(desired));
  EXPECT_EQ(trajectory.state(), StopTrajectoryState::kHolding);
  EXPECT_DOUBLE_EQ(trajectory.durationSeconds(), 0.0);
  EXPECT_EQ(trajectory.durationNs(), 0U);

  JointPoint sample;
  ASSERT_TRUE(trajectory.sample(0U, sample));
  EXPECT_EQ(sample.positions, desired.positions);
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    EXPECT_DOUBLE_EQ(sample.velocities[axis], 0.0);
    EXPECT_DOUBLE_EQ(sample.accelerations[axis], 0.0);
  }
}

TEST(StopTrajectory, ArmsShareOneStopTimeAndLiftStopsAlone)
{
  StopTrajectory trajectory;
  ASSERT_TRUE(trajectory.configure(makeEnvelope(), makeStopEnvelope()));
  JointPoint desired = makePoint(0.0, 0.0);
  desired.velocities[0] = 4.0;
  desired.velocities[1] = 2.0;
  desired.velocities[14] = 0.5;
  ASSERT_TRUE(trajectory.begin(desired));
  EXPECT_EQ(trajectory.state(), StopTrajectoryState::kStopping);
  EXPECT_GT(trajectory.durationSeconds(), 0.0);

  JointPoint terminal;
  ASSERT_TRUE(trajectory.sample(trajectory.durationNs(), terminal));
  EXPECT_EQ(trajectory.state(), StopTrajectoryState::kHolding);
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    EXPECT_DOUBLE_EQ(terminal.velocities[axis], 0.0);
    EXPECT_DOUBLE_EQ(terminal.accelerations[axis], 0.0);
    EXPECT_LE(terminal.positions[axis], 100.0);
    EXPECT_GE(terminal.positions[axis], -100.0);
  }
  EXPECT_GT(terminal.positions[0], 0.0);
  EXPECT_GT(terminal.positions[1], 0.0);
  EXPECT_GT(terminal.positions[14], 0.0);
}

TEST(StopTrajectory, TerminalOutsideThePositionMarginIsRejected)
{
  DynamicEnvelope envelope = makeEnvelope();
  envelope.axes[0].position_upper = 0.5;
  envelope.axes[0].position_margin_upper = 0.1;
  StopEnvelope stop = makeStopEnvelope();
  stop.deceleration[0] = 1.0;
  StopTrajectory trajectory;
  ASSERT_TRUE(trajectory.configure(envelope, stop));
  EXPECT_FALSE(trajectory.begin(makePoint(0.3, 1.0)));
  EXPECT_EQ(trajectory.state(), StopTrajectoryState::kIdle);
}

TEST(StopTrajectory, SampleHoldsTheTerminalAfterCompletion)
{
  StopTrajectory trajectory;
  ASSERT_TRUE(trajectory.configure(makeEnvelope(), makeStopEnvelope()));
  JointPoint desired = makePoint(0.0, 0.0);
  desired.velocities[0] = 1.0;
  ASSERT_TRUE(trajectory.begin(desired));
  JointPoint terminal;
  ASSERT_TRUE(trajectory.sample(trajectory.durationNs(), terminal));
  JointPoint held;
  ASSERT_TRUE(trajectory.sample(trajectory.durationNs() + kSecondNs, held));
  EXPECT_EQ(held.positions, terminal.positions);
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    EXPECT_DOUBLE_EQ(held.velocities[axis], 0.0);
    EXPECT_DOUBLE_EQ(held.accelerations[axis], 0.0);
  }
}

}  // namespace
}  // namespace ctrl_rolling_trajectory
