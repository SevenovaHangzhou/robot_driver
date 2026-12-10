#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <vector>

#include "ctrl_rolling_trajectory/stop_profile.hpp"
#include "stop_profile_golden.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{

constexpr double kTolerance = 1.0e-9;
constexpr double kArmDecelLow = 6.511125307490046;
constexpr double kArmDecelJ4 = 8.698895524864938;
constexpr double kArmDecelHigh = 15.62680545773123;
constexpr double kArmJerk = 250.0;
constexpr double kLiftDecel = 0.8;
constexpr double kLiftJerk = 20.0;

void expectAtRest(const StopProfile & profile, double v0, double a0, const char * label)
{
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
  ASSERT_TRUE(
    sample(profile, 0.0, v0, a0, profile.duration() + 1.0, position, velocity, acceleration))
    << label;
  EXPECT_LT(std::abs(velocity), 1.0e-7) << label << " velocity " << velocity;
  EXPECT_LT(std::abs(acceleration), 1.0e-6) << label << " acceleration " << acceleration;
}

double terminalPosition(const StopProfile & profile, double v0, double a0)
{
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
  EXPECT_TRUE(
    sample(profile, 0.0, v0, a0, profile.duration() + 1.0, position, velocity, acceleration));
  return position;
}

std::array<StopAxis, 15> makeGroupAxes()
{
  std::array<StopAxis, 15> axes{};
  for (std::size_t axis = 0U; axis < axes.size(); ++axis) {
    const std::size_t arm = axis % 7U;
    axes[axis].position = 0.0;
    axes[axis].acceleration = 0.0;
    axes[axis].lift = axis == 14U;
    if (axis == 14U) {
      axes[axis].velocity = 0.1646;
      axes[axis].deceleration = kLiftDecel;
      axes[axis].jerk = kLiftJerk;
    } else {
      axes[axis].velocity = 0.1 + 0.02 * static_cast<double>(axis);
      axes[axis].deceleration = arm == 3U ? kArmDecelJ4 : (arm < 3U ? kArmDecelLow : kArmDecelHigh);
      axes[axis].jerk = kArmJerk;
    }
  }
  return axes;
}

TEST(StopProfileGolden, MinimumTimeMatchesReference)
{
  for (const auto & golden : kStopProfileGolden) {
    StopProfile profile;
    ASSERT_TRUE(minimumTime(golden.v0, golden.a0, golden.decel, golden.jerk, profile));
    EXPECT_NEAR(profile.duration(), golden.t_min, kTolerance);
    EXPECT_NEAR(terminalPosition(profile, golden.v0, golden.a0), golden.d_min, kTolerance);
    EXPECT_LE(profile.peak, golden.decel * (1.0 + 1.0e-9));
    expectAtRest(profile, golden.v0, golden.a0, "minimum");
  }
}

TEST(StopProfileGolden, StretchedMatchesReference)
{
  for (const auto & golden : kStopProfileGolden) {
    StopProfile profile;
    ASSERT_TRUE(
      stretched(golden.v0, golden.a0, golden.decel, golden.jerk, golden.t_stretch, profile));
    EXPECT_NEAR(profile.duration(), golden.t_stretch, kTolerance);
    EXPECT_NEAR(terminalPosition(profile, golden.v0, golden.a0), golden.d_stretch, kTolerance);
    EXPECT_LE(profile.peak, golden.decel * (1.0 + 1.0e-9));
    expectAtRest(profile, golden.v0, golden.a0, "stretched");
  }
}

TEST(StopProfileReference, LiftAndArmValues)
{
  StopProfile lift;
  ASSERT_TRUE(minimumTime(0.1646, 0.0, kLiftDecel, kLiftJerk, lift));
  EXPECT_NEAR(lift.duration(), 0.245750000000, kTolerance);
  EXPECT_NEAR(terminalPosition(lift, 0.1646, 0.0), 0.020225225000, kTolerance);

  StopProfile arm;
  ASSERT_TRUE(minimumTime(0.5, 0.0, kArmDecelLow, kArmJerk, arm));
  EXPECT_NEAR(arm.duration(), 0.102836142672, kTolerance);
  EXPECT_NEAR(terminalPosition(arm, 0.5, 0.0), 0.025709035668, kTolerance);
}

TEST(StopProfileBoundary, ZeroStateHoldsAtZero)
{
  StopProfile profile;
  ASSERT_TRUE(minimumTime(0.0, 0.0, kArmDecelLow, kArmJerk, profile));
  EXPECT_DOUBLE_EQ(profile.duration(), 0.0);
  expectAtRest(profile, 0.0, 0.0, "zero");

  ASSERT_TRUE(stretched(0.0, 0.0, kArmDecelLow, kArmJerk, 0.5, profile));
  EXPECT_NEAR(profile.duration(), 0.5, kTolerance);
  expectAtRest(profile, 0.0, 0.0, "zero stretch");
}

TEST(StopProfileBoundary, ZeroVelocityNonzeroAcceleration)
{
  StopProfile profile;
  ASSERT_TRUE(minimumTime(0.0, 1.0, kArmDecelLow, kArmJerk, profile));
  EXPECT_GT(profile.duration(), 0.0);
  expectAtRest(profile, 0.0, 1.0, "a0 positive");
  ASSERT_TRUE(stretched(0.0, 1.0, kArmDecelLow, kArmJerk, profile.duration() + 0.1, profile));
  expectAtRest(profile, 0.0, 1.0, "a0 positive stretch");
}

TEST(StopProfileBoundary, AccelerationAtTheLimit)
{
  for (const double a0 : {kArmDecelLow, -kArmDecelLow}) {
    StopProfile profile;
    ASSERT_TRUE(minimumTime(0.5, a0, kArmDecelLow, kArmJerk, profile));
    expectAtRest(profile, 0.5, a0, "a0 limit");
    ASSERT_TRUE(stretched(0.5, a0, kArmDecelLow, kArmJerk, profile.duration() + 0.2, profile));
    expectAtRest(profile, 0.5, a0, "a0 limit stretch");
  }
}

TEST(StopProfileBoundary, ExactlyMinimumAndLongerDurations)
{
  StopProfile own;
  ASSERT_TRUE(minimumTime(0.5, 0.0, kArmDecelLow, kArmJerk, own));
  for (const double extra : {0.0, 1.0e-6, 1.0}) {
    StopProfile profile;
    ASSERT_TRUE(stretched(0.5, 0.0, kArmDecelLow, kArmJerk, own.duration() + extra, profile));
    EXPECT_NEAR(profile.duration(), own.duration() + extra, kTolerance);
    expectAtRest(profile, 0.5, 0.0, "duration boundary");
  }
}

TEST(StopProfileProperties, JerkStaysWithinLimit)
{
  constexpr double step = 1.0e-5;
  for (const auto & golden : kStopProfileGolden) {
    StopProfile profile;
    ASSERT_TRUE(
      stretched(golden.v0, golden.a0, golden.decel, golden.jerk, golden.t_stretch, profile));
    const double duration = profile.duration();
    for (double t = 0.0; t + step < duration; t += step) {
      double position = 0.0;
      double velocity = 0.0;
      double acceleration = 0.0;
      double next_position = 0.0;
      double next_velocity = 0.0;
      double next_acceleration = 0.0;
      ASSERT_TRUE(sample(profile, 0.0, golden.v0, golden.a0, t, position, velocity, acceleration));
      ASSERT_TRUE(sample(
        profile, 0.0, golden.v0, golden.a0, t + step, next_position, next_velocity,
        next_acceleration));
      const double estimated = (next_acceleration - acceleration) / step;
      EXPECT_LE(std::abs(estimated), golden.jerk * (1.0 + 1.0e-6) + 1.0e-6)
        << "t " << t << " v0 " << golden.v0;
    }
  }
}

TEST(StopProfileGroup, ArmsShareTimeAndLiftStopsAlone)
{
  const auto axes = makeGroupAxes();
  std::array<StopProfile, 15> profiles{};
  double common = 0.0;
  ASSERT_TRUE(groupStop(axes.data(), axes.size(), profiles.data(), &common));
  EXPECT_GT(common, 0.0);
  double expected_common = 0.0;
  for (std::size_t axis = 0U; axis < 14U; ++axis) {
    StopProfile own;
    ASSERT_TRUE(minimumTime(
      axes[axis].velocity, axes[axis].acceleration, axes[axis].deceleration, axes[axis].jerk, own));
    expected_common = std::max(expected_common, own.duration());
  }
  EXPECT_NEAR(common, expected_common, kTolerance);
  for (std::size_t axis = 0U; axis < 14U; ++axis) {
    EXPECT_NEAR(profiles[axis].duration(), common, kTolerance);
    expectAtRest(profiles[axis], axes[axis].velocity, axes[axis].acceleration, "arm");
  }
  StopProfile lift;
  ASSERT_TRUE(minimumTime(
    axes[14].velocity, axes[14].acceleration, axes[14].deceleration, axes[14].jerk, lift));
  EXPECT_NEAR(profiles[14].duration(), lift.duration(), kTolerance);
  expectAtRest(profiles[14], axes[14].velocity, axes[14].acceleration, "lift");
}

TEST(StopProfilePerformance, GroupStopAndSample)
{
  const auto axes = makeGroupAxes();
  std::array<StopProfile, 15> profiles{};
  std::vector<double> samples;
  samples.reserve(1000);
  volatile double sink = 0.0;
  for (int iteration = 0; iteration < 1000; ++iteration) {
    const auto start = std::chrono::steady_clock::now();
    ASSERT_TRUE(groupStop(axes.data(), axes.size(), profiles.data()));
    for (std::size_t axis = 0U; axis < axes.size(); ++axis) {
      double position = 0.0;
      double velocity = 0.0;
      double acceleration = 0.0;
      ASSERT_TRUE(sample(
        profiles[axis], 0.0, axes[axis].velocity, axes[axis].acceleration,
        profiles[axis].duration(), position, velocity, acceleration));
      sink = sink + position;
    }
    const auto stop = std::chrono::steady_clock::now();
    samples.push_back(std::chrono::duration<double, std::micro>(stop - start).count());
  }
  std::sort(samples.begin(), samples.end());
  std::cout << "groupStop+15 sample median: " << samples[samples.size() / 2U] << " us\n";
  EXPECT_GT(sink, -1.0e100);
}

}  // namespace
}  // namespace ctrl_rolling_trajectory
