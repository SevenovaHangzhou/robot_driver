#include <gtest/gtest.h>

#include "ctrl_rolling_trajectory/upper_rolling_engine.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{
ctrl_rolling_trajectory::DynamicEnvelope envelope()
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

UpperEngineConfiguration configuration()
{
  UpperEngineConfiguration value{};
  value.maximum_period_ns = 2'000'000U;
  value.stop_deceleration.fill(10.0);
  value.stop_jerk.fill(100.0);
  value.stop_lift.fill(false);
  value.stop_lift[14] = true;
  return value;
}

ctrl_rolling_trajectory::JointPoint point(std::uint64_t time_ns, double position, double velocity)
{
  ctrl_rolling_trajectory::JointPoint value{};
  value.time_ns = time_ns;
  value.positions.fill(position);
  value.velocities.fill(velocity);
  value.accelerations.fill(0.0);
  return value;
}

ctrl_rolling_trajectory::TrajectoryImage image(bool final)
{
  ctrl_rolling_trajectory::TrajectoryImage value{};
  value.point_count = 2U;
  value.generation = 1U;
  value.final = final;
  value.points[0] = point(0U, 0.0, 0.0);
  value.points[1] = point(1'000'000'000U, 1.0, 0.0);
  return value;
}
}  // namespace

TEST(UpperRollingEngineTest, SamplesAnInstalledImage)
{
  UpperRollingEngine engine;
  ASSERT_TRUE(engine.configure(configuration(), envelope()));
  ASSERT_TRUE(engine.reset(point(0U, 0.0, 0.0)));
  ASSERT_TRUE(engine.install(image(true)));
  ASSERT_TRUE(engine.step({0U, 1'000'000U, 1'000'000U, true}));
  EXPECT_EQ(engine.status().state, ctrl_rolling_trajectory::SessionState::kRunning);
  ASSERT_TRUE(engine.step({500'000'000U, 2'000'000U, 1'000'000U, true}));
  EXPECT_GT(engine.desired().positions[0], 0.0);
  ASSERT_TRUE(engine.step({1'000'000'000U, 3'000'000U, 1'000'000U, true}));
  EXPECT_TRUE(engine.status().planned_completion);
}

TEST(UpperRollingEngineTest, ProtectionStopUsesTheExistingStopProfile)
{
  UpperRollingEngine engine;
  ASSERT_TRUE(engine.configure(configuration(), envelope()));
  ASSERT_TRUE(engine.reset(point(0U, 0.0, 0.0)));
  ASSERT_TRUE(engine.install(image(false)));
  ASSERT_TRUE(engine.step({500'000'000U, 2'000'000U, 1'000'000U, true}));
  engine.request_stop();
  ASSERT_TRUE(engine.step({500'000'000U, 3'000'000U, 1'000'000U, true}));
  EXPECT_EQ(engine.status().state, ctrl_rolling_trajectory::SessionState::kStopping);
  EXPECT_FALSE(engine.status().fault);
  EXPECT_TRUE(engine.status().protection_stop);
  engine.request_stop();
  ASSERT_TRUE(engine.step({501'000'000U, 4'000'000U, 1'000'000U, true}));
  EXPECT_FALSE(engine.status().fault);
}

}  // namespace ctrl_rolling_trajectory
