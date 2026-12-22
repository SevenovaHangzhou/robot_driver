#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "ctrl_swerve/coordinated_reference.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{

// Synthetic geometry and limits; these are not a hardware calibration.
Geometry geometry()
{
  Geometry result;
  result.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : result.steering) {
    angle = {-3.0 * kPi / 4.0, 3.0 * kPi / 4.0, kPi / 12.0, 0.0};
  }
  return result;
}

Limits limits()
{
  Limits result;
  for (auto & module : result.modules) {
    module = {kPi / 2.0, kPi, 7.0, 2.0, 2.0, kPi, 7.0};
  }
  result.linear_speed = 1.0;
  result.angular_speed = 0.8;
  result.linear_acceleration = 1.0;
  result.angular_acceleration = 0.4;
  result.equivalent_jerk = 4.0;
  result.linear_deceleration = 1.0;  // symmetric: this file tests the generator, not braking
  result.braking_jerk = 4.0;
  result.centripetal_acceleration = 10.0;
  return result;
}

Seed seed_for(
  const Geometry & model, const BodyVector & velocity, const BodyVector & acceleration = {},
  const BodyVector & jerk = {})
{
  Seed result;
  result.velocity = velocity;
  result.acceleration = acceleration;
  result.jerk = jerk;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto p = model.locations[i];
    const double x = velocity[0] - velocity[2] * p.y;
    const double y = velocity[1] + velocity[2] * p.x;
    const double speed = std::hypot(x, y);
    double angle = speed == 0.0 ? 0.0 : std::atan2(y, x);
    if (angle > kPi / 2.0) {
      angle -= kPi;
    } else if (angle < -kPi / 2.0) {
      angle += kPi;
    }
    result.steering_angle[i] = angle;
    if (speed != 0.0) {
      const double ex = x / speed;
      const double ey = y / speed;
      const double ax = acceleration[0] - acceleration[2] * p.y;
      const double ay = acceleration[1] + acceleration[2] * p.x;
      const double jx = jerk[0] - jerk[2] * p.y;
      const double jy = jerk[1] + jerk[2] * p.x;
      result.steering_rate[i] = (ex * ay - ey * ax) / speed;
      result.steering_acceleration[i] =
        (ex * jy - ey * jx) / speed - 2.0 * result.steering_rate[i] * (ex * ax + ey * ay) / speed;
    }
  }
  return result;
}

void expect_coherent(const Geometry & model, const Sample & sample)
{
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    SCOPED_TRACE(i);
    const auto p = model.locations[i];
    EXPECT_NEAR(
      sample.wheel_speed[i] * std::cos(sample.steering_angle[i]),
      sample.velocity[0] - sample.velocity[2] * p.y, 1e-10);
    EXPECT_NEAR(
      sample.wheel_speed[i] * std::sin(sample.steering_angle[i]),
      sample.velocity[1] + sample.velocity[2] * p.x, 1e-10);
    const auto angle = model.steering[i];
    EXPECT_GE(sample.steering_angle[i], angle.minimum_rad + angle.margin_rad - 1e-10);
    EXPECT_LE(sample.steering_angle[i], angle.maximum_rad - angle.margin_rad + 1e-10);
  }
}

void expect_limits(const Geometry & model, const Limits & cap, const Sample & sample)
{
  double radius = 0.0;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    SCOPED_TRACE(i);
    const auto & m = cap.modules[i];
    EXPECT_LE(std::abs(sample.steering_rate[i]), m.steering_speed + 1e-8);
    EXPECT_LE(std::abs(sample.steering_acceleration[i]), m.steering_acceleration + 1e-8);
    EXPECT_LE(std::abs(sample.steering_jerk[i]), m.steering_jerk + 1e-8);
    EXPECT_LE(std::abs(sample.wheel_speed[i]), m.wheel_speed + 1e-8);
    EXPECT_LE(std::abs(sample.wheel_acceleration[i]), m.wheel_acceleration + 1e-8);
    radius = std::max(radius, std::hypot(model.locations[i].x, model.locations[i].y));
  }
  EXPECT_LE(std::hypot(sample.velocity[0], sample.velocity[1]), cap.linear_speed + 1e-8);
  EXPECT_LE(std::abs(sample.velocity[2]), cap.angular_speed + 1e-8);
  EXPECT_LE(
    std::hypot(sample.acceleration[0], sample.acceleration[1]), cap.linear_acceleration + 1e-8);
  EXPECT_LE(std::abs(sample.acceleration[2]), cap.angular_acceleration + 1e-8);
  EXPECT_LE(
    std::hypot(std::hypot(sample.jerk[0], sample.jerk[1]), radius * sample.jerk[2]),
    cap.equivalent_jerk + 1e-8);
}

TEST(CoordinatedReference, PreservesMovingBoundaryStateAndCommonVelocity)
{
  const auto model = geometry();
  const auto start = seed_for(model, {0.2, 0.0, 0.0}, {0.0, 0.015, 0.01}, {-0.003, 0.002, 0.0});
  const BodyVector target{0.1, 0.1, 0.02};
  const auto built = generate_common_reference(model, start, target, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference.has_value());
  const auto & reference = *built.reference;
  ReferenceJet first, last;
  ASSERT_TRUE(evaluate_reference(reference, 0.0, first));
  ASSERT_TRUE(evaluate_reference(reference, reference.duration_s, last));
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(first.velocity[i], start.velocity[i], 1e-12);
    EXPECT_NEAR(first.velocity_d1[i], start.acceleration[i], 1e-12);
    EXPECT_NEAR(first.velocity_d2[i], start.jerk[i], 1e-12);
    EXPECT_NEAR(last.velocity[i], target[i], 1e-12);
    EXPECT_NEAR(last.velocity_d1[i], 0.0, 1e-12);
    EXPECT_NEAR(last.velocity_d2[i], 0.0, 1e-12);
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_NEAR(first.modules[i].angle_d1, start.steering_rate[i], 1e-12);
    EXPECT_NEAR(first.modules[i].angle_d2, start.steering_acceleration[i], 1e-12);
  }
  for (int n = 0; n <= 400; ++n) {
    Sample sample;
    ASSERT_TRUE(sample_reference(reference, Phase{reference.duration_s * n / 400.0}, sample));
    expect_coherent(model, sample);
    expect_limits(model, limits(), sample);
  }
}

TEST(CoordinatedReference, MovingSteeringStopsWithoutFreezingItsHeading)
{
  const auto model = geometry();
  const auto cap = limits();
  const auto built =
    generate_common_reference(model, seed_for(model, {0.2, 0.0, 0.0}), {0.0, 0.2, 0.1}, 8.0, cap);
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto & reference = *built.reference;
  const double phase = 3.0;
  Sample before, at_stop;
  ASSERT_TRUE(sample_reference(reference, Phase{phase}, before));
  ASSERT_GT(std::abs(before.steering_rate[0]), 0.01);
  const auto stopping = begin_stop(reference, phase, cap);
  ASSERT_EQ(stopping.status, StopStatus::ready);
  ASSERT_TRUE(stopping.stop);
  ASSERT_TRUE(sample_stop(reference, *stopping.stop, 0.0, at_stop));
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_NEAR(at_stop.steering_angle[i], before.steering_angle[i], 1e-12);
    EXPECT_NEAR(at_stop.steering_rate[i], before.steering_rate[i], 1e-12);
    EXPECT_NEAR(at_stop.steering_acceleration[i], before.steering_acceleration[i], 1e-12);
    EXPECT_NEAR(at_stop.wheel_speed[i], before.wheel_speed[i], 1e-12);
  }
  for (int n = 0; n <= 600; ++n) {
    Sample sample;
    ASSERT_TRUE(
      sample_stop(reference, *stopping.stop, stopping.stop->duration_s * n / 600.0, sample));
    expect_coherent(model, sample);
    expect_limits(model, cap, sample);
  }
  Sample stopped, held;
  ASSERT_TRUE(sample_stop(reference, *stopping.stop, stopping.stop->duration_s, stopped));
  ASSERT_TRUE(sample_stop(reference, *stopping.stop, stopping.stop->duration_s + 1.0, held));
  EXPECT_GT(std::abs(stopped.steering_angle[0] - before.steering_angle[0]), 1e-4);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(stopped.wheel_speed[i], 0.0);
    EXPECT_DOUBLE_EQ(stopped.steering_rate[i], 0.0);
    EXPECT_DOUBLE_EQ(stopped.steering_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(stopped.steering_angle[i], held.steering_angle[i]);
  }
}

TEST(CoordinatedReference, StraightReversalKeepsPhysicalSteeringContinuous)
{
  const auto model = geometry();
  const auto built = generate_common_reference(
    model, seed_for(model, {0.2, 0.0, 0.0}), {-0.2, 0.0, 0.0}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  for (int n = 0; n <= 400; ++n) {
    Sample sample;
    ASSERT_TRUE(sample_reference(*built.reference, Phase{8.0 * n / 400.0}, sample));
    expect_coherent(model, sample);
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      EXPECT_NEAR(sample.steering_angle[i], 0.0, 1e-12);
      EXPECT_NEAR(sample.steering_rate[i], 0.0, 1e-12);
      EXPECT_NEAR(sample.wheel_speed[i], sample.velocity[0], 1e-12);
    }
  }
  ReferenceJet middle, end;
  ASSERT_TRUE(evaluate_reference(*built.reference, 4.0, middle));
  ASSERT_TRUE(evaluate_reference(*built.reference, 8.0, end));
  EXPECT_NEAR(middle.modules[0].speed, 0.0, 1e-12);
  EXPECT_NEAR(end.modules[0].speed, -0.2, 1e-12);
}

TEST(CoordinatedReference, AStationaryICRWheelDoesNotInvalidateOtherWheelMotion)
{
  const auto model = geometry();
  const BodyVector around_first{model.locations[0].y * 0.2, -model.locations[0].x * 0.2, 0.2};
  auto start = seed_for(model, around_first);
  start.steering_angle[0] = 0.25;
  const auto built = generate_common_reference(model, start, around_first, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto stopping = begin_stop(*built.reference, 1.0, limits());
  ASSERT_EQ(stopping.status, StopStatus::ready);
  ASSERT_TRUE(stopping.stop);
  for (int n = 0; n <= 200; ++n) {
    Sample sample;
    ASSERT_TRUE(
      sample_stop(*built.reference, *stopping.stop, stopping.stop->duration_s * n / 200.0, sample));
    expect_coherent(model, sample);
    EXPECT_NEAR(sample.wheel_speed[0], 0.0, 1e-12);
    EXPECT_NEAR(sample.steering_angle[0], 0.25, 1e-12);
  }
}

TEST(CoordinatedReference, LeavingAnICRRequiresCompatibleHeldSteering)
{
  const auto model = geometry();
  auto start = seed_for(model, {model.locations[0].y * 0.2, -model.locations[0].x * 0.2, 0.2});
  BodyVector target = start.velocity;
  target[0] += 0.1;
  start.steering_angle[0] = 0.0;
  auto result = generate_common_reference(model, start, target, 8.0, limits());
  ASSERT_EQ(result.status, BuildStatus::ready);
  ASSERT_TRUE(result.reference);
  ReferenceJet zero, moving;
  ASSERT_TRUE(evaluate_reference(*result.reference, 0.0, zero));
  ASSERT_TRUE(evaluate_reference(*result.reference, 1.0, moving));
  EXPECT_NEAR(zero.modules[0].speed, 0.0, 1e-12);
  EXPECT_NEAR(zero.modules[0].angle, 0.0, 1e-12);
  EXPECT_GT(moving.modules[0].speed, 0.0);
  start.steering_angle[0] = kPi / 2.0;
  result = generate_common_reference(model, start, target, 8.0, limits());
  EXPECT_EQ(result.status, BuildStatus::needs_reorientation);
  EXPECT_FALSE(result.reference.has_value());
}

TEST(CoordinatedReference, UnalignedRestDoesNotReleaseDriveMotion)
{
  const auto model = geometry();
  Seed start;
  start.steering_angle.fill(kPi / 2.0);
  const auto built = generate_common_reference(model, start, {0.2, 0.0, 0.0}, 8.0, limits());
  EXPECT_EQ(built.status, BuildStatus::needs_reorientation);
  EXPECT_FALSE(built.reference);
}

TEST(CoordinatedReference, SoftAngleLimitIsNotReplacedByMechanicalTravel)
{
  const auto model = geometry();
  const double initial_angle = 115.0 * kPi / 180.0;
  const double target_angle = 130.0 * kPi / 180.0;
  Seed start;
  start.velocity = {0.15 * std::cos(initial_angle), 0.15 * std::sin(initial_angle), 0.0};
  start.steering_angle.fill(initial_angle);
  const BodyVector target{0.15 * std::cos(target_angle), 0.15 * std::sin(target_angle), 0.0};
  const auto built = generate_common_reference(model, start, target, 8.0, limits());
  EXPECT_NE(built.status, BuildStatus::ready);
  EXPECT_FALSE(built.reference);
}

TEST(CoordinatedReference, InteriorSteeringExcursionCannotHideBehindValidEndpoints)
{
  const auto model = geometry();
  const double angle = 115.0 * kPi / 180.0;
  Seed start;
  start.velocity = {0.15 * std::cos(angle), 0.15 * std::sin(angle), 0.0};
  start.acceleration = {-0.15 * std::sin(angle), 0.15 * std::cos(angle), 0.0};
  start.jerk = {-0.15 * std::cos(angle), -0.15 * std::sin(angle), 0.0};
  start.steering_angle.fill(angle);
  start.steering_rate.fill(1.0);
  const auto built = generate_common_reference(model, start, start.velocity, 8.0, limits());
  EXPECT_NE(built.status, BuildStatus::ready);
  EXPECT_FALSE(built.reference);
}

TEST(CoordinatedReference, ZeroWheelSpeedDoesNotDiscardNonzeroAcceleration)
{
  const auto model = geometry();
  Seed start;
  start.acceleration = {0.02, 0.0, 0.0};
  const auto built = generate_common_reference(model, start, {0.2, 0.0, 0.0}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto stopping = begin_stop(*built.reference, 0.0, limits());
  ASSERT_EQ(stopping.status, StopStatus::ready);
  ASSERT_TRUE(stopping.stop);
  Sample first;
  ASSERT_TRUE(sample_stop(*built.reference, *stopping.stop, 0.0, first));
  EXPECT_NEAR(first.acceleration[0], 0.02, 1e-12);
}

TEST(CoordinatedReference, StoppedReferenceHoldsItsSteeringWithoutExtraMotion)
{
  const auto model = geometry();
  Seed start;
  start.steering_angle = {0.2, -0.3, 0.4, -0.5};
  const auto built = generate_common_reference(model, start, {}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto stopping = begin_stop(*built.reference, 2.0, limits());
  ASSERT_EQ(stopping.status, StopStatus::already_stopped);
  ASSERT_TRUE(stopping.stop);
  Sample held;
  ASSERT_TRUE(sample_stop(*built.reference, *stopping.stop, 1.0, held));
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(held.steering_angle[i], start.steering_angle[i]);
    EXPECT_DOUBLE_EQ(held.wheel_speed[i], 0.0);
  }
}

TEST(CoordinatedReference, ExhaustedGeometryCannotInventAStopTrajectory)
{
  const auto model = geometry();
  const auto start = seed_for(model, {0.2, 0.0, 0.0});
  const auto built = generate_common_reference(model, start, start.velocity, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto stopping = begin_stop(*built.reference, built.reference->duration_s - 0.001, limits());
  EXPECT_EQ(stopping.status, StopStatus::outside_stop_domain);
  EXPECT_FALSE(stopping.stop);
  EXPECT_LT(built.reference->track_end_s, built.reference->duration_s);
}

TEST(CoordinatedReference, IntervalEnvelopeContainsTheWholeEvaluatedSubinterval)
{
  const auto model = geometry();
  const auto built = generate_common_reference(
    model, seed_for(model, {0.2, 0.0, 0.0}), {0.0, 0.2, 0.1}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  ReferenceBounds bound;
  ASSERT_TRUE(bound_reference(*built.reference, 2.0, 4.0, bound));
  for (int n = 0; n <= 400; ++n) {
    ReferenceJet point;
    ASSERT_TRUE(evaluate_reference(*built.reference, 2.0 + 2.0 * n / 400.0, point));
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      const auto & m = point.modules[i];
      const auto & b = bound.modules[i];
      EXPECT_GE(m.angle, b.minimum_angle - 1e-10);
      EXPECT_LE(m.angle, b.maximum_angle + 1e-10);
      EXPECT_LE(std::abs(m.angle_d1), b.steering_derivatives[0] + 1e-10);
      EXPECT_LE(std::abs(m.angle_d2), b.steering_derivatives[1] + 1e-10);
      EXPECT_LE(std::abs(m.angle_d3), b.steering_derivatives[2] + 1e-10);
      EXPECT_LE(std::abs(m.speed), b.wheel_derivatives[0] + 1e-10);
      EXPECT_LE(std::abs(m.speed_d1), b.wheel_derivatives[1] + 1e-10);
    }
  }
}

TEST(CoordinatedReference, PhaseChainRuleMatchesPhysicalTimeDifferences)
{
  const auto model = geometry();
  const auto built = generate_common_reference(
    model, seed_for(model, {0.2, 0.0, 0.0}), {0.0, 0.2, 0.1}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  constexpr double h = 0.002;
  std::array<Sample, 5> samples;
  for (int n = -2; n <= 2; ++n) {
    const double t = static_cast<double>(n) * h;
    const Phase phase{
      3.0 + 0.7 * t - 0.2 * t * t + 0.05 * t * t * t, 0.7 - 0.4 * t + 0.15 * t * t, -0.4 + 0.3 * t,
      0.3};
    ASSERT_TRUE(
      sample_reference(*built.reference, phase, samples[static_cast<std::size_t>(n + 2)]));
  }
  const auto & center = samples[2];
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto angle = [&](std::size_t n) { return samples[n].steering_angle[i]; };
    EXPECT_NEAR(center.steering_rate[i], (angle(3) - angle(1)) / (2.0 * h), 1e-5);
    EXPECT_NEAR(
      center.steering_acceleration[i], (angle(3) - 2.0 * angle(2) + angle(1)) / (h * h), 1e-5);
    EXPECT_NEAR(
      center.steering_jerk[i],
      (angle(4) - 2.0 * angle(3) + 2.0 * angle(1) - angle(0)) / (2.0 * h * h * h), 1e-4);
    EXPECT_NEAR(
      center.wheel_acceleration[i],
      (samples[3].wheel_speed[i] - samples[1].wheel_speed[i]) / (2.0 * h), 1e-5);
  }
}

TEST(CoordinatedReference, InvalidQueriesDoNotReplaceAValidOutput)
{
  const auto model = geometry();
  const auto start = seed_for(model, {0.2, 0.0, 0.0});
  const auto built = generate_common_reference(model, start, start.velocity, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  Sample output;
  output.velocity = {11.0, 12.0, 13.0};
  EXPECT_FALSE(sample_reference(*built.reference, Phase{-0.1}, output));
  EXPECT_EQ(output.velocity, (BodyVector{11.0, 12.0, 13.0}));
  EXPECT_FALSE(sample_reference(
    *built.reference, Phase{0.0, std::numeric_limits<double>::quiet_NaN()}, output));
  EXPECT_EQ(output.velocity, (BodyVector{11.0, 12.0, 13.0}));
  EXPECT_FALSE(evaluate_stop(PhaseStop{0.0, 1.0}, -0.1));
}

TEST(CoordinatedReference, TargetIsReachedBeforeItsStoppingReserve)
{
  const auto model = geometry();
  const BodyVector target{0.0, 0.2, 0.1};
  const auto built =
    generate_common_reference(model, seed_for(model, {0.2, 0.0, 0.0}), target, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto & reference = *built.reference;
  Sample reached, reserve;
  ASSERT_TRUE(sample_reference(reference, Phase{reference.track_end_s}, reached));
  ASSERT_TRUE(sample_reference(reference, Phase{reference.duration_s}, reserve));
  for (std::size_t i = 0; i < target.size(); ++i) {
    EXPECT_NEAR(reached.velocity[i], target[i], 1e-12);
    EXPECT_DOUBLE_EQ(reached.acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(reached.jerk[i], 0.0);
    EXPECT_DOUBLE_EQ(reserve.velocity[i], reached.velocity[i]);
  }
  expect_coherent(model, reached);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(reached.steering_rate[i], 0.0);
    EXPECT_DOUBLE_EQ(reached.steering_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(reached.steering_angle[i], reserve.steering_angle[i]);
  }
  const auto stopping = begin_stop(reference, reference.track_end_s, limits());
  ASSERT_EQ(stopping.status, StopStatus::ready);
  ASSERT_TRUE(stopping.stop);
  Sample stopped;
  ASSERT_TRUE(sample_stop(reference, *stopping.stop, stopping.stop->duration_s, stopped));
  for (double speed : stopped.wheel_speed) {
    EXPECT_DOUBLE_EQ(speed, 0.0);
  }
}

TEST(CoordinatedReference, RestCanCancelNonzeroJerkWithoutStartingToMove)
{
  const auto model = geometry();
  Seed start;
  start.jerk = {0.02, 0.0, 0.0};
  const auto built = generate_common_reference(model, start, {0.2, 0.0, 0.0}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  const auto stopping = begin_stop(*built.reference, 0.0, limits());
  ASSERT_EQ(stopping.status, StopStatus::already_stopped);
  ASSERT_TRUE(stopping.stop);
  for (double elapsed : {0.0, 1.0}) {
    Sample held;
    ASSERT_TRUE(sample_stop(*built.reference, *stopping.stop, elapsed, held));
    EXPECT_EQ(held.velocity, BodyVector{});
    EXPECT_EQ(held.acceleration, BodyVector{});
    EXPECT_EQ(held.jerk, BodyVector{});
    EXPECT_EQ(held.steering_angle, start.steering_angle);
  }
}

TEST(CoordinatedReference, ZeroSpeedDeparturePreservesExplicitSteeringDerivatives)
{
  const auto model = geometry();
  Seed start;
  start.acceleration = {0.02, 0.0, 0.0};
  start.jerk = {0.0, 0.004, 0.0};
  start.steering_rate.fill(0.1);
  start.steering_acceleration.fill(0.003125);
  const auto built = generate_common_reference(model, start, {0.15, 0.04, 0.0}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  Sample first;
  ASSERT_TRUE(sample_reference(*built.reference, Phase{0.0}, first));
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(first.wheel_speed[i], 0.0);
    EXPECT_NEAR(first.steering_rate[i], start.steering_rate[i], 1e-12);
    EXPECT_NEAR(first.steering_acceleration[i], start.steering_acceleration[i], 1e-12);
  }
  start.steering_acceleration.fill(0.0);
  const auto incompatible =
    generate_common_reference(model, start, {0.15, 0.04, 0.0}, 8.0, limits());
  EXPECT_EQ(incompatible.status, BuildStatus::needs_reorientation);
  EXPECT_FALSE(incompatible.reference);
}

TEST(CoordinatedReference, ZeroTargetCannotFreezeNonzeroTerminalSteeringRate)
{
  const auto model = geometry();
  const auto start = seed_for(model, {0.2, 0.0, 0.0}, {0.0, 0.01, 0.0});
  const auto built = generate_common_reference(model, start, {}, 8.0, limits());
  EXPECT_EQ(built.status, BuildStatus::needs_reorientation);
  EXPECT_FALSE(built.reference);
}

TEST(CoordinatedReference, InvalidLimitsCannotAuthorizeGenerationOrStopping)
{
  const auto model = geometry();
  const auto start = seed_for(model, {0.2, 0.0, 0.0});
  const auto built = generate_common_reference(model, start, start.velocity, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  for (double value :
       {0.0, -1.0, std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()}) {
    auto cap = limits();
    cap.modules[2].wheel_acceleration = value;
    const auto invalid = generate_common_reference(model, start, start.velocity, 8.0, cap);
    EXPECT_EQ(invalid.status, BuildStatus::invalid_input);
    EXPECT_FALSE(invalid.reference);
    const auto stopping = begin_stop(*built.reference, 0.0, cap);
    EXPECT_EQ(stopping.status, StopStatus::invalid_input);
    EXPECT_FALSE(stopping.stop);
  }
}

TEST(CoordinatedReference, SteeringAccelerationWithoutBrakeMarginRejectsStop)
{
  const auto model = geometry();
  const auto built = generate_common_reference(
    model, seed_for(model, {0.2, 0.0, 0.0}), {0.0, 0.2, 0.1}, 8.0, limits());
  ASSERT_EQ(built.status, BuildStatus::ready);
  ASSERT_TRUE(built.reference);
  auto cap = limits();
  // Stops use the steering braking acceleration: without headroom there no stop law exists.
  cap.modules[0].steering_braking_acceleration =
    built.reference->envelope.modules[0].steering_derivatives[1];
  const auto stopping = begin_stop(*built.reference, 3.0, cap);
  EXPECT_EQ(stopping.status, StopStatus::outside_stop_domain);
  EXPECT_FALSE(stopping.stop);
}

TEST(CoordinatedReference, GenerationCannotUseStopLimitsForOrdinaryAcceleration)
{
  auto cap = limits();
  cap.linear_acceleration = 0.1;
  const auto model = geometry();
  const auto built =
    generate_common_reference(model, seed_for(model, {}), {0.4, 0.0, 0.0}, 2.0, cap);
  EXPECT_EQ(built.status, BuildStatus::dynamic_limit);
  EXPECT_FALSE(built.reference);
}

}  // namespace
}  // namespace ctrl_swerve::coordinated
