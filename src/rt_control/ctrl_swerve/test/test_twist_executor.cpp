#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <thread>

#include "ctrl_swerve/twist_executor.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{
constexpr double kDeg = kPi / 180.0;
constexpr std::int64_t kStep = 4000000;  // 4 ms virtual RT period

// Synthetic values shaped like the Advantech chassis; not a calibration or capability record.
Geometry model()
{
  Geometry result;
  result.locations = {{{0.305, 0.305}, {0.305, -0.305}, {-0.305, 0.305}, {-0.305, -0.305}}};
  for (auto & angle : result.steering) {angle = {-120.0 * kDeg, 120.0 * kDeg, 0.0, 0.0};}
  return result;
}

// The 2026-12-02 governed profile (user-approved values); synthetic otherwise.
Limits caps()
{
  Limits result;
  for (auto & module : result.modules) {
    module = {60.0 * kDeg, 180.0 * kDeg, 450.0 * kDeg, 1.2, 2.0, 270.0 * kDeg, 900.0 * kDeg};
  }
  result.linear_speed = 1.2;
  result.angular_speed = 1.0;
  result.linear_acceleration = 0.5;
  result.linear_deceleration = 1.0;
  result.angular_acceleration = 1.0;
  result.equivalent_jerk = 1.0;
  result.braking_jerk = 2.0;
  result.centripetal_acceleration = 0.5;
  return result;
}

// A generous virtual lead keeps the test independent of host speed; the worker runs in real
// time while the RT step advances 4 ms of virtual time per real millisecond.
TwistTiming timing() {return {1.0, 0.5, 0.05};}

struct Driver
{
  TwistExecutor executor{model(), caps(), GovernorOptions{}, timing()};
  std::int64_t now{1000000000LL};
  TwistExecutorState last{};
  bool have_last{false};

  // Steps until the virtual clock passes `until`, refreshing the Twist every 50 ms when asked,
  // and checks that consecutive references never jump beyond the configured rates.
  void run(double seconds, const BodyVector * target, bool healthy = true,
    const std::array<double, 4> & hold = {})
  {
    const std::int64_t until = now + static_cast<std::int64_t>(seconds * 1e9);
    std::int64_t last_command = 0;
    while (now < until) {
      if (target && now - last_command >= 50000000LL) {
        executor.set_target(*target, now);
        last_command = now;
      }
      const auto state = executor.step(now, healthy, hold);
      if (state.reference_valid && have_last && last.reference_valid) {
        expect_bounded_step(last.reference, state.reference);
      }
      last = state;
      have_last = true;
      now += kStep;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  static void expect_bounded_step(const Sample & a, const Sample & b)
  {
    const auto cap = caps();
    const double dt = kStep * 1e-9;
    const double slack = 1e-9;
    ASSERT_LE(std::hypot(b.velocity[0] - a.velocity[0], b.velocity[1] - a.velocity[1]),
      cap.linear_deceleration * dt + slack);
    ASSERT_LE(std::abs(b.velocity[2] - a.velocity[2]), cap.angular_acceleration * dt + slack);
    for (std::size_t i = 0; i < 4; ++i) {
      ASSERT_LE(std::abs(b.steering_angle[i] - a.steering_angle[i]),
        cap.modules[i].steering_speed * dt + slack);
      ASSERT_LE(std::abs(b.steering_rate[i] - a.steering_rate[i]),
        cap.modules[i].steering_acceleration * dt + slack);
      ASSERT_LE(std::abs(b.wheel_speed[i] - a.wheel_speed[i]),
        cap.modules[i].wheel_acceleration * dt + slack);
    }
  }
};

TEST(TwistExecutor, FollowsStreamedTwistAndBrakesWhenTheStreamGoesStale)
{
  Driver d;
  d.executor.activate({});
  const BodyVector forward{0.3, 0.0, 0.0};
  d.run(8.0, &forward);
  ASSERT_TRUE(d.last.reference_valid);
  EXPECT_EQ(d.last.phase, TwistPhase::transition);
  EXPECT_NEAR(d.last.reference.velocity[0], 0.3, 1e-9);
  EXPECT_GT(d.executor.statistics().plans, 0U);
  // No Twist for longer than the timeout: the RT step brakes on its own and then holds.
  d.run(0.6, nullptr);
  EXPECT_EQ(d.last.phase, TwistPhase::stopping);
  d.run(10.0, nullptr);
  EXPECT_EQ(d.last.phase, TwistPhase::holding);
  for (std::size_t i = 0; i < 4; ++i) {EXPECT_EQ(d.last.reference.wheel_speed[i], 0.0);}
}

TEST(TwistExecutor, TargetChangesWhileMovingHandOffContinuously)
{
  Driver d;
  d.executor.activate({});
  const BodyVector forward{0.4, 0.0, 0.0};
  const BodyVector arc{0.3, 0.0, 0.25};
  const BodyVector crab{0.0, 0.3, 0.0};
  d.run(6.0, &forward);
  d.run(6.0, &arc);
  EXPECT_NEAR(d.last.reference.velocity[2], 0.25, 1e-9);
  d.run(14.0, &crab);
  EXPECT_NEAR(d.last.reference.velocity[1], 0.3, 1e-9);
  EXPECT_NEAR(d.last.reference.velocity[0], 0.0, 1e-9);
  const BodyVector zero{};
  d.run(10.0, &zero);
  EXPECT_EQ(d.last.phase, TwistPhase::holding);
  EXPECT_EQ(d.last.reference.velocity, (BodyVector{0.0, 0.0, 0.0}));
}

TEST(TwistExecutor, UnhealthyStepBlocksAndResumesFromHeldAngles)
{
  Driver d;
  d.executor.activate({});
  const BodyVector forward{0.3, 0.0, 0.0};
  d.run(1.0, &forward);
  d.run(0.1, &forward, false);
  EXPECT_EQ(d.last.phase, TwistPhase::blocked);
  EXPECT_FALSE(d.last.reference_valid);
  const std::array<double, 4> hold{0.1, -0.1, 0.2, -0.2};
  d.have_last = false;
  d.run(0.1, nullptr, true, hold);
  EXPECT_EQ(d.last.phase, TwistPhase::holding);
  ASSERT_TRUE(d.last.reference_valid);
  EXPECT_EQ(d.last.reference.steering_angle, hold);
  // Twists received before the block never restart motion.
  d.run(1.5, nullptr, true, hold);
  EXPECT_EQ(d.last.phase, TwistPhase::holding);
}
}  // namespace
}  // namespace ctrl_swerve::coordinated
