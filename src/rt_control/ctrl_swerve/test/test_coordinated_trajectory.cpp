#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include "ctrl_swerve/coordinated_trajectory.hpp"
#include "ctrl_swerve/path_stop.hpp"
#include "ctrl_swerve/twist_governor.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{
// Synthetic geometry and limits, not hardware calibration.
Geometry geometry()
{
  Geometry result{};
  result.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : result.steering) {
    angle = {-4.0, 4.0, 0.0, 0.0};
  }
  return result;
}

Limits limits()
{
  Limits result{};
  result.linear_speed = 2.0;
  result.angular_speed = 2.0;
  result.linear_acceleration = 2.0;
  result.angular_acceleration = 2.0;
  result.equivalent_jerk = 8.0;
  result.linear_deceleration = 2.0;
  result.braking_jerk = 8.0;
  result.centripetal_acceleration = 10.0;
  for (auto & module : result.modules) {
    module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};
  }
  return result;
}

TEST(CoordinatedTrajectory, SpliceAndPreviewAgreeAtNanosecondSeams)
{
  TrajectoryRequest request{};
  request.count = 2;
  request.track_end_s = 0.12;
  request.segments[0].duration_s = 0.08;
  request.segments[1].duration_s = 0.1;
  Trajectory suffix{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), suffix), BuildStatus::ready);
  request.count = 1;
  request.track_end_s = 0.7;
  request.segments[0].duration_s = 1.;
  Timeline original{}, joined{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), original.path), BuildStatus::ready);
  original.owners[0] = {1'000'000'000, 1};
  ASSERT_EQ(
    splice(original, 1'010'000'000, {1'300'000'000, 2}, suffix, joined), SpliceStatus::ready);
  std::size_t index = 0;
  ASSERT_TRUE(trajectory_segment_index(joined.path, joined.phase(1'379'999'999), index));
  EXPECT_EQ(index, 1U);
  for (auto sample :
       {joined.phase(1'380'000'000), joined.phase(1'380'000'001),
        plan_seconds(joined.phase(1'378'000'000) + 0.002)}) {
    ASSERT_TRUE(trajectory_segment_index(joined.path, sample, index));
    EXPECT_EQ(index, 2U);
  }
  EXPECT_EQ(plan_seconds(0.08000000025), 0.08000000025);
}

void seed_moving(PolynomialSegment & segment)
{
  const auto model = geometry();
  const auto & c = segment.velocity_coefficients;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto p = model.locations[i];
    const double x = c[0][0] - p.y * c[2][0];
    const double y = c[1][0] + p.x * c[2][0];
    const double dx = (c[0][1] - p.y * c[2][1]) / segment.duration_s;
    const double dy = (c[1][1] + p.x * c[2][1]) / segment.duration_s;
    const double ddx = 2.0 * (c[0][2] - p.y * c[2][2]) / segment.duration_s / segment.duration_s;
    const double ddy = 2.0 * (c[1][2] + p.x * c[2][2]) / segment.duration_s / segment.duration_s;
    if (x == 0.0 && y == 0.0) {
      continue;
    }
    const double norm2 = x * x + y * y;
    segment.steering_angle[i] = std::atan2(y, x);
    segment.steering_rate[i] = (x * dy - y * dx) / norm2;
    segment.steering_acceleration[i] =
      (x * ddy - y * ddx) / norm2 - 2.0 * segment.steering_rate[i] * (x * dx + y * dy) / norm2;
  }
}

TrajectoryRequest curved_request()
{
  TrajectoryRequest result{};
  result.count = 2U;
  result.track_end_s = 1.0;
  auto & a = result.segments[0];
  a.duration_s = 1.0;
  a.velocity_coefficients[0][0] = 0.2;
  a.velocity_coefficients[1] = {0.0, 0.01, 0.001, 0.0, 0.0, 0.0};
  a.velocity_coefficients[2][0] = 0.02;
  seed_moving(a);
  auto & b = result.segments[1];
  b.duration_s = 5.0;
  b.velocity_coefficients[0][0] = 0.2;
  b.velocity_coefficients[1] = {0.011, 0.06, 0.025, 0.0, 0.0, 0.0};
  b.velocity_coefficients[2][0] = 0.02;
  seed_moving(b);
  return result;
}

void expect_coherent_and_bounded(const Sample & sample)
{
  const auto model = geometry();
  const auto cap = limits();
  EXPECT_LE(std::hypot(sample.velocity[0], sample.velocity[1]), cap.linear_speed);
  EXPECT_LE(std::abs(sample.velocity[2]), cap.angular_speed);
  EXPECT_LE(std::hypot(sample.acceleration[0], sample.acceleration[1]), cap.linear_acceleration);
  EXPECT_LE(std::abs(sample.acceleration[2]), cap.angular_acceleration);
  EXPECT_LE(
    std::hypot(std::hypot(sample.jerk[0], sample.jerk[1]), 0.5 * sample.jerk[2]),
    cap.equivalent_jerk + 1e-10);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto p = model.locations[i];
    const auto & m = cap.modules[i];
    EXPECT_NEAR(
      sample.wheel_speed[i] * std::cos(sample.steering_angle[i]),
      sample.velocity[0] - p.y * sample.velocity[2], 1e-12);
    EXPECT_NEAR(
      sample.wheel_speed[i] * std::sin(sample.steering_angle[i]),
      sample.velocity[1] + p.x * sample.velocity[2], 1e-12);
    EXPECT_LE(std::abs(sample.wheel_speed[i]), m.wheel_speed);
    EXPECT_LE(std::abs(sample.wheel_acceleration[i]), m.wheel_acceleration + 1e-10);
    EXPECT_LE(std::abs(sample.steering_rate[i]), m.steering_speed);
    EXPECT_LE(std::abs(sample.steering_acceleration[i]), m.steering_acceleration + 1e-10);
    EXPECT_LE(std::abs(sample.steering_jerk[i]), m.steering_jerk + 1e-10);
  }
}

TEST(CoordinatedTrajectory, KeepsPolynomialJetsAtSeamsAndFinalEndpoint)
{
  const auto request = curved_request();
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  EXPECT_DOUBLE_EQ(trajectory.duration_s, 6.0);
  EXPECT_DOUBLE_EQ(trajectory.track_end_s, request.track_end_s);
  for (std::size_t i = 0; i < request.count; ++i) {
    EXPECT_EQ(
      trajectory.segments[i].velocity_coefficients, request.segments[i].velocity_coefficients);
    EXPECT_DOUBLE_EQ(trajectory.segments[i].duration_s, request.segments[i].duration_s);
  }
  ReferenceJet left{}, seam{}, right{}, terminal{};
  ASSERT_TRUE(evaluate_reference(trajectory.segments[0], 1.0, left));
  ASSERT_TRUE(evaluate_trajectory(trajectory, 1.0, seam));
  ASSERT_TRUE(evaluate_reference(trajectory.segments[1], 0.0, right));
  ASSERT_TRUE(evaluate_trajectory(trajectory, 6.0, terminal));
  EXPECT_EQ(seam.velocity, right.velocity);
  EXPECT_EQ(seam.velocity_d1, right.velocity_d1);
  EXPECT_EQ(seam.velocity_d2, right.velocity_d2);
  EXPECT_NEAR(left.velocity_d1[1], 0.012, 1e-15);
  EXPECT_NEAR(seam.velocity_d1[1], 0.012, 1e-15);
  EXPECT_NEAR(terminal.velocity_d1[1], 0.022, 1e-15);
  EXPECT_NEAR(terminal.velocity_d2[1], 0.002, 1e-15);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_NEAR(left.modules[i].angle_d1, right.modules[i].angle_d1, 1e-14);
    EXPECT_NEAR(left.modules[i].angle_d2, right.modules[i].angle_d2, 1e-14);
    EXPECT_GT(std::abs(terminal.modules[i].angle_d1), 0.01);
  }
  ReferenceBounds endpoint{};
  ASSERT_TRUE(bound_reference(trajectory.segments[1], 5.0, 5.0, endpoint));
  EXPECT_GE(endpoint.planar[1], std::abs(terminal.velocity_d1[1]));
  EXPECT_GE(endpoint.planar[2], std::abs(terminal.velocity_d2[1]));
  EXPECT_GE(endpoint.modules[0].steering_derivatives[0], std::abs(terminal.modules[0].angle_d1));
  EXPECT_GE(endpoint.modules[0].steering_derivatives[1], std::abs(terminal.modules[0].angle_d2));
  EXPECT_GE(endpoint.modules[0].steering_derivatives[2], std::abs(terminal.modules[0].angle_d3));
  EXPECT_GE(endpoint.modules[0].wheel_derivatives[1], std::abs(terminal.modules[0].speed_d1));
}

TEST(CoordinatedTrajectory, SamplesEveryTransmittedQuinticCoefficientWithoutHermiteConversion)
{
  TrajectoryRequest request{};
  request.count = 1U;
  request.segments[0].duration_s = 4.0;
  request.segments[0].velocity_coefficients[0] = {0.1, 0.02, 0.003, 0.001, 0.0002, 0.0001};
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  const auto & p = request.segments[0].velocity_coefficients[0];
  for (unsigned int n = 0; n <= 40U; ++n) {
    const double u = n / 40.0;
    double expected = 0.0;
    double derivative = 0.0;
    double second = 0.0;
    for (std::size_t j = 0; j < p.size(); ++j) {
      expected += p[j] * std::pow(u, static_cast<int>(j));
      if (j > 0U) {
        derivative += static_cast<double>(j) * p[j] * std::pow(u, static_cast<int>(j - 1U)) / 4.0;
      }
      if (j > 1U) {
        second +=
          static_cast<double>(j * (j - 1U)) * p[j] * std::pow(u, static_cast<int>(j - 2U)) / 16.0;
      }
    }
    Sample sample{};
    ASSERT_TRUE(sample_trajectory(trajectory, Phase{4.0 * u}, sample));
    EXPECT_NEAR(sample.velocity[0], expected, 1e-15);
    EXPECT_NEAR(sample.acceleration[0], derivative, 1e-15);
    EXPECT_NEAR(sample.jerk[0], second, 1e-15);
    expect_coherent_and_bounded(sample);
  }
}

TEST(CoordinatedTrajectory, AbsoluteSeamTolerancesIncludeBoundaryAndRejectLargerSteps)
{
  for (unsigned field = 0; field < 9; ++field) {
    // Body twist and its derivative, then steering angle, rate and acceleration.
    const double limit = (field >= 3 && field < 6) || field == 8 ? 1e-3 : 1e-4;
    for (const double delta :
         {limit, -limit, std::nextafter(limit, 1.), -std::nextafter(limit, 1.)}) {
      SCOPED_TRACE(field);
      TrajectoryRequest request{};
      request.count = 2;
      request.track_end_s = .5;
      auto & left = request.segments[0];
      auto & right = request.segments[1];
      left.duration_s = right.duration_s = 1.;
      if (field < 6) {
        // Select a fixed wheel branch even when the initial velocity is zero.
        auto & c = right.velocity_coefficients[field % 3];
        c[0] = 1.;
        seed_moving(right);
        left.steering_angle = right.steering_angle;
        c[0] = field < 3 ? delta : 0.;
        c[1] = field < 3 ? 0. : delta;
      } else {
        left.kind = right.kind = PolynomialSegment::Kind::steer;
        right.steering_coefficients[3][field - 6] = field == 8 ? delta / 2 : delta;
        if (field == 6) {
          right.steering_angle[3] = delta;
        }
        if (field == 7) {
          right.steering_rate[3] = delta;
        }
        if (field == 8) {
          right.steering_acceleration[3] = delta;
        }
      }
      Trajectory output{};
      EXPECT_EQ(
        admit_trajectory(geometry(), request, limits(), output),
        std::abs(delta) <= limit ? BuildStatus::ready : BuildStatus::needs_reorientation);
    }
  }
}

TEST(CoordinatedTrajectory, WheelSpeedCanExceedToleranceEvenWhenBodyComponentsDoNot)
{
  TrajectoryRequest request{};
  request.count = 2;
  request.track_end_s = .5;
  auto & left = request.segments[0];
  auto & right = request.segments[1];
  left.duration_s = right.duration_s = 1.;
  right.velocity_coefficients[0][0] = 9e-5;
  right.velocity_coefficients[2][0] = 9e-5;
  seed_moving(right);
  left.steering_angle = right.steering_angle;
  Trajectory output{};
  EXPECT_EQ(
    admit_trajectory(geometry(), request, limits(), output), BuildStatus::needs_reorientation);
}

TEST(CoordinatedTrajectory, RejectsBodyAndSteeringSeamDiscontinuities)
{
  // The polynomial uses normalized time. Scale the perturbations so the
  // resulting physical acceleration and steering acceleration exceed 1e-3.
  constexpr double steps[] = {0.001, 0.01, 0.1};
  for (unsigned int derivative = 0; derivative < 3U; ++derivative) {
    auto request = curved_request();
    request.segments[1].velocity_coefficients[0][derivative] += steps[derivative];
    seed_moving(request.segments[1]);
    Trajectory output{};
    output.duration_s = 123.0;
    EXPECT_EQ(
      admit_trajectory(geometry(), request, limits(), output), BuildStatus::needs_reorientation);
    EXPECT_DOUBLE_EQ(output.duration_s, 123.0);
    EXPECT_EQ(output.count, 0U);
  }
  for (unsigned int derivative = 0; derivative < 3U; ++derivative) {
    auto request = curved_request();
    auto & segment = request.segments[1];
    if (derivative == 0U) {
      segment.steering_angle[0] += kPi;
    }
    if (derivative == 1U) {
      segment.steering_rate[0] += 0.001;
    }
    if (derivative == 2U) {
      segment.steering_acceleration[0] += 0.001;
    }
    Trajectory output{};
    EXPECT_NE(admit_trajectory(geometry(), request, limits(), output), BuildStatus::ready);
  }
}

TEST(CoordinatedTrajectory, RejectsInsufficientReserveAndDynamicOrSteeringLimits)
{
  auto request = curved_request();
  request.track_end_s = 6.0;
  Trajectory output{};
  output.track_end_s = 123.0;
  EXPECT_EQ(
    admit_trajectory(geometry(), request, limits(), output), BuildStatus::outside_stop_domain);
  EXPECT_DOUBLE_EQ(output.track_end_s, 123.0);
  request = curved_request();
  auto cap = limits();
  cap.linear_speed = 0.1;
  EXPECT_EQ(admit_trajectory(geometry(), request, cap, output), BuildStatus::dynamic_limit);
  cap = limits();
  cap.modules[0].steering_speed = 0.001;
  EXPECT_EQ(admit_trajectory(geometry(), request, cap, output), BuildStatus::dynamic_limit);
  auto model = geometry();
  model.steering[0].maximum_rad = 0.02;
  EXPECT_EQ(admit_trajectory(model, request, limits(), output), BuildStatus::steering_limit);
}

TEST(CoordinatedTrajectory, OrdinarySegmentsCannotBorrowStopDerivativeLimits)
{
  for (int violation = 0; violation < 4; ++violation) {
    SCOPED_TRACE(violation);
    auto cap = limits();
    cap.linear_deceleration = 1.0;
    PolynomialSegment segment{};
    segment.duration_s = 1.0;
    if (violation < 2) {
      segment.velocity_coefficients[0][0] = 0.2;
      if (violation == 0) {
        cap.linear_acceleration = 0.1;
        segment.velocity_coefficients[0][1] = 0.2;
      } else {
        cap.equivalent_jerk = 0.1;
        segment.velocity_coefficients[0][2] = 0.1;
      }
    } else {
      segment.kind = PolynomialSegment::Kind::steer;
      for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
        segment.steering_angle[i] = 0.1;
        segment.steering_coefficients[i][0] = 0.1;
        if (violation == 2) {
          cap.modules[i].steering_acceleration = 0.1;
          segment.steering_coefficients[i][2] = 0.1;
          segment.steering_acceleration[i] = 0.2;
        } else {
          cap.modules[i].steering_jerk = 0.3;
          segment.steering_coefficients[i][3] = 0.1;
        }
      }
    }
    Reference output;
    output.duration_s = 123.0;
    EXPECT_EQ(
      admit_polynomial_reference(geometry(), segment, cap, output), BuildStatus::dynamic_limit);
    EXPECT_EQ(output.duration_s, 123.0);
    // It is geometrically valid and stoppable under the larger braking capability. That
    // capability must never authorize the same derivatives during ordinary TRACK.
    ASSERT_EQ(
      admit_polynomial_reference(geometry(), segment, braking_limits(cap), output),
      BuildStatus::ready);
    EXPECT_TRUE(conservative_stop_duration(output.envelope, cap));
  }
}

TEST(CoordinatedTrajectory, StopStillUsesIndependentDeceleration)
{
  auto cap = limits();
  cap.linear_acceleration = 0.1;
  cap.linear_deceleration = 1.0;
  PolynomialSegment cruise{};
  cruise.duration_s = 5.0;
  cruise.velocity_coefficients[0][0] = 0.4;
  Reference reference;
  ASSERT_EQ(admit_polynomial_reference(geometry(), cruise, cap, reference), BuildStatus::ready);
  const auto stopping = begin_stop(reference, 0.0, cap);
  ASSERT_TRUE(stopping.stop);
  double peak = 0.0;
  for (int k = 0; k <= 100; ++k) {
    Sample sample;
    ASSERT_TRUE(
      sample_stop(reference, *stopping.stop, stopping.stop->duration_s * k / 100.0, sample));
    peak = std::max(peak, std::abs(sample.acceleration[0]));
  }
  EXPECT_GT(peak, cap.linear_acceleration);
  EXPECT_LE(peak, cap.linear_deceleration + 1e-10);
}

TEST(CoordinatedTrajectory, StopsAcrossSeamWithOnePhaseAndTrueTerminalRest)
{
  Trajectory trajectory{};
  ASSERT_EQ(
    admit_trajectory(geometry(), curved_request(), limits(), trajectory), BuildStatus::ready);
  const auto stopping = begin_trajectory_stop(trajectory, 0.95, limits());
  ASSERT_EQ(stopping.status, StopStatus::ready);
  ASSERT_TRUE(stopping.stop);
  ASSERT_GT(0.95 + stopping.stop->duration_s / 2.0, 1.0);
  Sample track{}, initial{};
  ASSERT_TRUE(sample_trajectory(trajectory, Phase{0.95}, track));
  ASSERT_TRUE(sample_trajectory_stop(trajectory, *stopping.stop, 0.0, initial));
  EXPECT_EQ(initial.velocity, track.velocity);
  EXPECT_EQ(initial.acceleration, track.acceleration);
  EXPECT_EQ(initial.steering_rate, track.steering_rate);
  EXPECT_EQ(initial.steering_acceleration, track.steering_acceleration);
  for (unsigned int n = 0; n <= 100U; ++n) {
    Sample sample{};
    ASSERT_TRUE(sample_trajectory_stop(
      trajectory, *stopping.stop, stopping.stop->duration_s * n / 100.0, sample));
    expect_coherent_and_bounded(sample);
  }
  Sample terminal{}, held{};
  ASSERT_TRUE(
    sample_trajectory_stop(trajectory, *stopping.stop, stopping.stop->duration_s, terminal));
  ASSERT_TRUE(
    sample_trajectory_stop(trajectory, *stopping.stop, stopping.stop->duration_s + 1.0, held));
  EXPECT_EQ(terminal.velocity, BodyVector{});
  EXPECT_EQ(terminal.acceleration, BodyVector{});
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(terminal.wheel_speed[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.wheel_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_rate[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_angle[i], held.steering_angle[i]);
  }
  EXPECT_EQ(
    begin_trajectory_stop(trajectory, trajectory.track_end_s, limits()).status, StopStatus::ready);
  EXPECT_EQ(
    begin_trajectory_stop(trajectory, trajectory.duration_s, limits()).status,
    StopStatus::outside_stop_domain);
}

Limits path_limits()
{
  auto cap = limits();
  cap.linear_deceleration = 1.5;
  cap.braking_jerk = 6.;
  cap.equivalent_jerk = 1.;
  cap.linear_acceleration = cap.angular_acceleration = 1.;
  return cap;
}

TEST(PathStop, FixedScrewCanBrakeJustBeforeADoubleRoot)
{
  const auto cap = path_limits();
  TrajectoryRequest request{};
  request.count = 1;
  auto & segment = request.segments[0];
  segment.duration_s = .02;
  // The whole screw decelerates as (1-u)^2. A sample based on an integral
  // number of milliseconds misses ill-conditioned phases at the very end.
  const BodyVector start{6.562e-6, -8.19e-11, -2.0615e-4};
  for (std::size_t i = 0; i < start.size(); ++i) {
    segment.velocity_coefficients[i] = {start[i], -2 * start[i], start[i]};
  }
  seed_moving(segment);
  segment.steering_rate.fill(0.);
  segment.steering_acceleration.fill(0.);
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  for (int ns : {1, 17, 3127, 8031, 9040, 9928, 10146, 53000, 302000, 1000000}) {
    SCOPED_TRACE(ns);
    const double start_s = segment.duration_s - ns * 1e-9;
    const auto stop = begin_path_stop(path, start_s, cap);
    ASSERT_TRUE(stop);
    EXPECT_GT(stop->duration_s, 0.);
    EXPECT_LE(stop->end_phase_s, segment.duration_s);
    Sample track{}, sample{};
    Phase phase{};
    ASSERT_TRUE(sample_trajectory(path, {start_s}, track));
    double previous = start_s;
    for (int i = 0; i <= 16; ++i) {
      SCOPED_TRACE(i);
      ASSERT_TRUE(sample_path_stop(path, *stop, stop->duration_s * i / 16, cap, sample, phase));
      EXPECT_GE(phase.position_s, previous);
      EXPECT_LE(phase.position_s, stop->end_phase_s);
      previous = phase.position_s;
      if (!i) {
        EXPECT_EQ(sample.velocity, track.velocity);
        EXPECT_EQ(sample.acceleration, track.acceleration);
      }
      EXPECT_EQ(sample.steering_angle, track.steering_angle);
    }
    EXPECT_EQ(sample.velocity, BodyVector{});
    EXPECT_EQ(sample.acceleration, BodyVector{});
  }
}

TEST(PathStop, RollingStopConsumesOnlyTheVisiblePrefixThenTheInstalledSuffix)
{
  const auto cap = path_limits();
  TrajectoryRequest req{};
  req.count = 1;
  req.track_end_s = 1.;
  auto & s = req.segments[0];
  s.duration_s = 2.;
  s.velocity_coefficients[0] = {.4, .2};
  Trajectory packet{};
  Timeline old{}, merged{}, empty{};
  ASSERT_EQ(admit_trajectory(geometry(), req, cap, packet), BuildStatus::ready);
  ASSERT_EQ(splice(empty, 0, {100'000'000, 1}, packet, old), SpliceStatus::ready);
  s.velocity_coefficients[0] = {.41, .2, -.15};
  ASSERT_EQ(admit_trajectory(geometry(), req, cap, packet), BuildStatus::ready);
  ASSERT_EQ(splice(old, 120'000'000, {200'000'000, 2}, packet, merged), SpliceStatus::ready);
  ASSERT_DOUBLE_EQ(merged.path.segments[0].duration_s, 2.);
  ASSERT_NEAR(merged.path.segment_end_s[0], .1, 1e-15);
  const auto stop = begin_path_stop(merged.path, .09, cap);
  ASSERT_TRUE(stop);
  ASSERT_EQ(stop->count, 2U);
  EXPECT_NEAR(stop->spans[0].last_s, .1, 1e-15);
  EXPECT_NEAR(stop->spans[1].distance, .004095, 1e-14);
  Sample sample{};
  Phase phase{};
  for (int tick = 0; tick <= 1000; ++tick) {
    ASSERT_TRUE(sample_path_stop(merged.path, *stop, .001 * tick, cap, sample, phase));
    const double t = phase.position_s - .1;
    const double nominal = .41 + .1 * t - (t > 0 ? .0375 * t * t : 0.);
    EXPECT_NEAR(sample.velocity[0], nominal * phase.rate, 1e-12);
  }
  EXPECT_EQ(sample.velocity, BodyVector{});
}

TEST(PathStop, StraightRampDoesNotChaseTheNextTarget)
{
  const auto cap = path_limits();
  TrajectoryRequest request{};
  request.count = 1;
  auto & segment = request.segments[0];
  segment.duration_s = 3.;
  segment.velocity_coefficients[0] = {.2, 1.5};
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  const auto stop = begin_path_stop(path, 0., cap);
  ASSERT_TRUE(stop);
  Sample sample{};
  Phase phase{};
  const double peak_time = .5 / cap.braking_jerk;
  ASSERT_TRUE(sample_path_stop(path, *stop, peak_time, cap, sample, phase));
  EXPECT_NEAR(sample.velocity[0], .2 + .5 * .5 / (2 * cap.braking_jerk), 1e-12);
  double previous = sample.velocity[0];
  for (double t = peak_time; t < stop->duration_s; t += .001) {
    ASSERT_TRUE(sample_path_stop(path, *stop, t, cap, sample, phase));
    EXPECT_LE(sample.velocity[0], previous + 1e-12);
    previous = sample.velocity[0];
  }
  ASSERT_TRUE(sample_path_stop(path, *stop, stop->duration_s + .1, cap, sample, phase));
  EXPECT_EQ(sample.velocity, BodyVector{});
  EXPECT_EQ(sample.acceleration, BodyVector{});
  EXPECT_LT(phase.position_s, stop->duration_s / 2);
  EXPECT_FALSE(begin_path_stop(path, 2.999, cap));
}

TEST(PathStop, ReserveUsesTheActualDeadlineInsteadOfTheLargestEarlierSpeed)
{
  const auto cap = path_limits();
  TrajectoryRequest request{};
  request.count = 2;
  auto & ramp = request.segments[0];
  ramp.duration_s = 2.;
  ramp.velocity_coefficients[0] = {.8, -1.4, .7};
  request.segments[1].duration_s = .3;
  request.segments[1].velocity_coefficients[0][0] = .1;
  request.track_end_s = 2.1;
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  const auto old = conservative_stop_duration(path.envelope, cap);
  ASSERT_TRUE(old);
  EXPECT_GT(*old / 2, path.duration_s - path.track_end_s);
  ASSERT_TRUE(begin_path_stop(path, path.track_end_s, cap));
  std::array<ReferenceBounds, kMaximumTrajectorySegments> bounds{};
  for (unsigned i = 0; i < request.count; ++i) {
    bounds[i] = path.segments[i].envelope;
  }
  ASSERT_EQ(
    admit_trajectory_with_bounds(geometry(), request, bounds, cap, path), BuildStatus::ready);
  request.track_end_s = 2.29;
  EXPECT_EQ(
    admit_trajectory_with_bounds(geometry(), request, bounds, cap, path),
    BuildStatus::outside_stop_domain);
  EXPECT_DOUBLE_EQ(path.track_end_s, 2.1);
}

TEST(PathStop, ShortSteeringWindowBrakesInsideTheAvailableAngle)
{
  const auto cap = path_limits();
  TrajectoryRequest request{};
  request.count = 1;
  request.track_end_s = .04;
  auto & s = request.segments[0];
  s.kind = PolynomialSegment::Kind::steer;
  s.duration_s = .5;
  s.steering_coefficients[0] = {0., .05, .125};
  s.steering_rate[0] = .1;
  s.steering_acceleration[0] = 1.;
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  const auto stop = begin_path_stop(path, request.track_end_s, cap);
  ASSERT_TRUE(stop);
  EXPECT_LE(stop->end_phase_s, s.duration_s);
  Sample output{};
  Phase phase{};
  for (int tick = 0; tick <= 1000; ++tick) {
    ASSERT_TRUE(sample_path_stop(path, *stop, tick * .001, cap, output, phase));
    EXPECT_EQ(output.velocity, BodyVector{});
    EXPECT_LE(std::abs(output.steering_jerk[0]), cap.modules[0].steering_braking_jerk);
  }
  EXPECT_DOUBLE_EQ(output.steering_rate[0], 0.);
  EXPECT_DOUBLE_EQ(output.steering_acceleration[0], 0.);
  EXPECT_FALSE(begin_path_stop(path, .499, cap));
}

TEST(PathStop, ATrackAngularBoundAtTheLimitDoesNotExhaustScalarBraking)
{
  const auto cap = path_limits();
  TrajectoryRequest request{};
  request.count = 1;
  request.track_end_s = .1;
  auto & s = request.segments[0];
  s.duration_s = 1.;
  s.velocity_coefficients[2][0] = .6;
  seed_moving(s);
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  std::array<ReferenceBounds, kMaximumTrajectorySegments> bounds{};
  bounds[0] = path.segments[0].envelope;
  bounds[0].angular[1] = cap.angular_acceleration;
  EXPECT_FALSE(conservative_stop_duration(bounds[0], cap));
  EXPECT_EQ(
    admit_trajectory_with_bounds(geometry(), request, bounds, cap, path), BuildStatus::ready);
  bounds[0].angular[1] += .01;
  EXPECT_EQ(
    admit_trajectory_with_bounds(geometry(), request, bounds, cap, path),
    BuildStatus::dynamic_limit);
}

TEST(PathStop, TurnWithOneWheelCrossingZeroCanBrakeWithoutChangingBranch)
{
  auto cap = path_limits();
  for (auto & m : cap.modules) {
    m.steering_speed = 1.05;
    m.steering_braking_jerk = 15.7;
    m.steering_braking_acceleration = 4.71;
  }
  TrajectoryRequest request{};
  request.count = 1;
  request.track_end_s = .02;
  auto & s = request.segments[0];
  s.duration_s = .8;
  // Front axle has no transverse speed. The inside drive passes through zero
  // while the rear modules are steering. All coefficients are synthetic.
  s.velocity_coefficients[0] = {.13, -.19, .065};
  s.velocity_coefficients[2][0] = .4;
  s.velocity_coefficients[1][0] = -geometry().locations[0].x * s.velocity_coefficients[2][0];
  seed_moving(s);
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  auto stop = begin_path_stop(path, 0., cap);
  ASSERT_TRUE(stop);
  bool reversed = false;
  Sample sample{};
  Phase phase{};
  for (int tick = 0; tick <= 1000; ++tick) {
    ASSERT_TRUE(sample_path_stop(path, *stop, stop->duration_s * tick / 1000., cap, sample, phase));
    EXPECT_DOUBLE_EQ(sample.steering_angle[0], 0.);
    reversed |= sample.wheel_speed[0] < 0.;
    EXPECT_LE(std::abs(sample.steering_rate[2]), cap.modules[2].steering_speed);
    EXPECT_LE(std::abs(sample.steering_jerk[2]), cap.modules[2].steering_braking_jerk);
  }
  EXPECT_TRUE(reversed);
  EXPECT_EQ(sample.velocity, BodyVector{});
}

TEST(PathStop, ConstantSpeedAndSpinUseEquivalentDeceleration)
{
  const auto cap = path_limits();
  for (const bool spin : {false, true}) {
    TrajectoryRequest request{};
    request.count = 1;
    auto & segment = request.segments[0];
    segment.duration_s = 4.;
    segment.velocity_coefficients[spin ? 2 : 0][0] = spin ? 1.48 : .74;
    seed_moving(segment);
    Trajectory path{};
    ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
    const auto stop = begin_path_stop(path, 1., cap);
    ASSERT_TRUE(stop);
    EXPECT_NEAR(stop->duration_s, .74 / 1.5 + 1.5 / 6., 1e-12);
    EXPECT_NEAR(stop->end_phase_s, 1. + stop->duration_s / 2, 1e-12);
    Sample sample{};
    Phase phase{};
    ASSERT_TRUE(sample_path_stop(path, *stop, .3, cap, sample, phase));
    EXPECT_NEAR(sample.acceleration[spin ? 2 : 0], spin ? -3. : -1.5, 1e-12);
    EXPECT_FALSE(sample_path_stop(path, *stop, -1., cap, sample, phase));
  }
}

TEST(PathStop, CurveRetainsGeometryAndDerivativesAcrossSeam)
{
  const auto cap = path_limits();
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), curved_request(), cap, path), BuildStatus::ready);
  const auto stop = begin_path_stop(path, .95, cap);
  ASSERT_TRUE(stop);
  ASSERT_GT(stop->end_phase_s, 1.);
  Sample track{}, sample{};
  Phase phase{};
  ASSERT_TRUE(sample_trajectory(path, {.95}, track));
  ASSERT_TRUE(sample_path_stop(path, *stop, 0., cap, sample, phase));
  EXPECT_EQ(sample.velocity, track.velocity);
  EXPECT_EQ(sample.acceleration, track.acceleration);
  EXPECT_EQ(sample.steering_acceleration, track.steering_acceleration);
  EXPECT_LT(std::abs(stop->ramps[0].jerk), cap.braking_jerk);
  double previous = .95;
  for (int k = 0; k <= 1000; ++k) {
    ASSERT_TRUE(sample_path_stop(path, *stop, k * stop->duration_s / 1000, cap, sample, phase));
    EXPECT_GE(phase.position_s, previous);
    previous = phase.position_s;
    ASSERT_TRUE(sample_trajectory(path, {phase.position_s}, track));
    EXPECT_EQ(sample.steering_angle, track.steering_angle);
    expect_coherent_and_bounded(sample);
  }
  EXPECT_DOUBLE_EQ(phase.position_s, stop->end_phase_s);
  EXPECT_EQ(sample.velocity, BodyVector{});
}

TEST(PathStop, InPlaceSteeringNeverEntersMotion)
{
  auto cap = path_limits();
  TransitionPlan plan{};
  ASSERT_EQ(plan_from_rest(geometry(), cap, {}, {0., .25, 0.}, {}, plan), TransitionStatus::ready);
  TrajectoryRequest request{};
  ASSERT_TRUE(export_request(geometry(), cap, plan, 1., request));
  Trajectory path{};
  ASSERT_EQ(admit_trajectory(geometry(), request, cap, path), BuildStatus::ready);
  ASSERT_TRUE(plan.has_steer);
  for (double s : {0., plan.steer.total_s / 2, plan.steer.total_s - .001}) {
    const auto stop = begin_path_stop(path, s, cap);
    ASSERT_TRUE(stop);
    EXPECT_LE(stop->end_phase_s, plan.steer.total_s + 1e-12);
    for (unsigned k = 0; k <= 201; ++k) {
      Sample sample{};
      Phase phase{};
      ASSERT_TRUE(sample_path_stop(path, *stop, stop->duration_s * k / 200, cap, sample, phase));
      EXPECT_EQ(sample.velocity, BodyVector{});
      for (const double w : sample.wheel_speed) {
        EXPECT_EQ(w, 0.);
      }
      if (k > 200) {
        for (const double rate : sample.steering_rate) {
          EXPECT_EQ(rate, 0.);
        }
      }
    }
  }
}

TEST(CoordinatedTrajectory, SupportsConstantIcrAndSignedReversalWithoutAngleFlips)
{
  TrajectoryRequest request{};
  request.count = 1U;
  auto & segment = request.segments[0];
  segment.duration_s = 8.0;
  const auto center = geometry().locations[0];
  segment.velocity_coefficients[0][0] = center.y * 0.1;
  segment.velocity_coefficients[1][0] = -center.x * 0.1;
  segment.velocity_coefficients[2][0] = 0.1;
  seed_moving(segment);
  segment.steering_angle[0] = 0.3;
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  Sample sample{};
  ASSERT_TRUE(sample_trajectory(trajectory, Phase{3.0}, sample));
  EXPECT_DOUBLE_EQ(sample.wheel_speed[0], 0.0);
  EXPECT_DOUBLE_EQ(sample.steering_angle[0], 0.3);
  expect_coherent_and_bounded(sample);
  request = {};
  request.count = 1U;
  request.segments[0].duration_s = 8.0;
  request.segments[0].velocity_coefficients[0] = {0.2, -0.4, 0.0, 0.0, 0.0, 0.0};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  for (double phase : {0.0, 4.0, 8.0}) {
    ASSERT_TRUE(sample_trajectory(trajectory, Phase{phase}, sample));
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      EXPECT_DOUBLE_EQ(sample.steering_angle[i], 0.0);
      EXPECT_NEAR(sample.wheel_speed[i], 0.2 - 0.05 * phase, 1e-15);
    }
  }
}

TEST(CoordinatedTrajectory, AdmitsCompatibleNoncollinearZeroSpeedStart)
{
  TrajectoryRequest request{};
  request.count = 1U;
  auto & segment = request.segments[0];
  segment.duration_s = 4.0;
  // U = u * (0.2, 0.04*u, 0): theta'(0)=0.05, theta''(0)=0.
  segment.velocity_coefficients[0][1] = 0.2;
  segment.velocity_coefficients[1][2] = 0.04;
  segment.steering_rate.fill(0.05);
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  Sample sample{};
  ASSERT_TRUE(sample_trajectory(trajectory, Phase{0.0}, sample));
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(sample.wheel_speed[i], 0.0);
    EXPECT_NEAR(sample.steering_rate[i], 0.05, 1e-15);
    EXPECT_DOUBLE_EQ(sample.steering_acceleration[i], 0.0);
  }
  segment.steering_rate.fill(0.0);
  EXPECT_EQ(
    admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::needs_reorientation);
}

TEST(CoordinatedTrajectory, RejectsUnresolvedInteriorZeroWithoutFabricatingSpeed)
{
  TrajectoryRequest request{};
  request.count = 1U;
  auto & segment = request.segments[0];
  segment.duration_s = 8.0;
  segment.velocity_coefficients[0] = {0.1, -0.2, 0.0, 0.0, 0.0, 0.0};
  segment.velocity_coefficients[1] = {-0.01, 0.04, -0.04, 0.0, 0.0, 0.0};
  seed_moving(segment);
  Trajectory output{};
  EXPECT_NE(admit_trajectory(geometry(), request, limits(), output), BuildStatus::ready);
}

TEST(CoordinatedTrajectory, InvalidRequestsAndSamplesLeaveOutputsUntouched)
{
  auto request = curved_request();
  Trajectory output{};
  output.duration_s = 123.0;
  request.count = kMaximumTrajectorySegments + 1U;
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::invalid_input);
  request.count = 0U;
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::invalid_input);
  request = curved_request();
  request.segments[0].duration_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::invalid_input);
  EXPECT_DOUBLE_EQ(output.duration_s, 123.0);
  request = curved_request();
  request.segments[0].velocity_coefficients[2][5] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::invalid_input);
  ASSERT_EQ(admit_trajectory(geometry(), curved_request(), limits(), output), BuildStatus::ready);
  Sample sample{};
  sample.velocity[0] = 123.0;
  EXPECT_FALSE(sample_trajectory(output, Phase{-1.0}, sample));
  EXPECT_FALSE(sample_trajectory(output, Phase{7.0}, sample));
  EXPECT_FALSE(sample_trajectory(output, Phase{0.0, -1.0}, sample));
  EXPECT_FALSE(sample_trajectory_stop(output, PhaseStop{0.0, 1.0}, -1.0, sample));
  EXPECT_DOUBLE_EQ(sample.velocity[0], 123.0);
  Reference reference{};
  reference.duration_s = 123.0;
  EXPECT_EQ(
    admit_polynomial_reference(geometry(), request.segments[0], limits(), reference),
    BuildStatus::invalid_input);
  EXPECT_DOUBLE_EQ(reference.duration_s, 123.0);
}

TEST(CoordinatedTrajectory, AdmitsMaximumBoundedSegmentCountAndStationaryStop)
{
  TrajectoryRequest request{};
  request.count = kMaximumTrajectorySegments;
  request.track_end_s = 16.0;
  for (auto & segment : request.segments) {
    segment.duration_s = 1.0;
  }
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::ready);
  EXPECT_DOUBLE_EQ(trajectory.duration_s, 16.0);
  const auto stopping = begin_trajectory_stop(trajectory, 16.0, limits());
  ASSERT_EQ(stopping.status, StopStatus::already_stopped);
  ASSERT_TRUE(stopping.stop);
  Sample sample{};
  ASSERT_TRUE(sample_trajectory_stop(trajectory, *stopping.stop, 0.0, sample));
  EXPECT_EQ(sample.velocity, BodyVector{});
}
void equivalence_requests(std::vector<TrajectoryRequest> & requests)
{
  std::mt19937 random(0x5070U);
  const std::array<BodyVector, 5> directions{
    {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.7, 0.7, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.2, 0.3}}};
  for (const auto & direction : directions) {
    for (unsigned int trial = 0U; trial < 5U; ++trial) {
      const double scale = 0.15 + static_cast<double>(random() % 1000U) / 10000.0;
      auto target = direction;
      for (auto & value : target) {
        value *= scale;
      }
      TransitionPlan initial{};
      ASSERT_EQ(
        plan_from_rest(geometry(), limits(), {}, target, GovernorOptions{}, initial),
        TransitionStatus::ready);
      TrajectoryRequest request{};
      ASSERT_TRUE(export_request(geometry(), limits(), initial, 1.0, request));
      requests.push_back(request);
      // Replan while moving at the first plan's target, retaining its wheel headings.
      for (auto & value : target) {
        value *= 1.2;
      }
      TransitionPlan replacement{};
      ASSERT_EQ(
        plan_from_plan(
          geometry(), limits(), initial, initial.time_to_target_s, target, GovernorOptions{},
          replacement),
        TransitionStatus::ready);
      ASSERT_TRUE(export_request(geometry(), limits(), replacement, 1.0, request));
      requests.push_back(request);
    }
  }
}

void expect_bounds_equal(const ReferenceBounds & left, const ReferenceBounds & right)
{
  EXPECT_EQ(left.planar, right.planar);
  EXPECT_EQ(left.angular, right.angular);
  EXPECT_EQ(left.equivalent, right.equivalent);
  EXPECT_EQ(left.centripetal, right.centripetal);
  for (std::size_t i = 0U; i < kSwerveModuleCount; ++i) {
    EXPECT_EQ(left.modules[i].minimum_angle, right.modules[i].minimum_angle);
    EXPECT_EQ(left.modules[i].maximum_angle, right.modules[i].maximum_angle);
    EXPECT_EQ(left.modules[i].steering_derivatives, right.modules[i].steering_derivatives);
    EXPECT_EQ(left.modules[i].wheel_derivatives, right.modules[i].wheel_derivatives);
  }
}

void expect_samples_equal(const Sample & left, const Sample & right)
{
  EXPECT_EQ(left.velocity, right.velocity);
  EXPECT_EQ(left.acceleration, right.acceleration);
  EXPECT_EQ(left.jerk, right.jerk);
  EXPECT_EQ(left.steering_angle, right.steering_angle);
  EXPECT_EQ(left.steering_rate, right.steering_rate);
  EXPECT_EQ(left.steering_acceleration, right.steering_acceleration);
  EXPECT_EQ(left.steering_jerk, right.steering_jerk);
  EXPECT_EQ(left.wheel_speed, right.wheel_speed);
  EXPECT_EQ(left.wheel_acceleration, right.wheel_acceleration);
}

void admission_timing();

TEST(CoordinatedTrajectory, ExternalBoundsExactlyReproduceFullAdmission)
{
  if (std::getenv("SWERVE_ADMISSION_TIMING")) {
    admission_timing();
  }
  std::vector<TrajectoryRequest> requests;
  equivalence_requests(requests);
  ASSERT_EQ(requests.size(), 50U);
  for (const auto & request : requests) {
    Trajectory full{}, supplied{};
    const auto original = admit_trajectory(geometry(), request, limits(), full);
    ASSERT_EQ(original, BuildStatus::ready);
    std::array<ReferenceBounds, kMaximumTrajectorySegments> bounds{};
    for (std::size_t i = 0U; i < full.count; ++i) {
      bounds[i] = full.segments[i].envelope;
    }
    ASSERT_EQ(
      admit_trajectory_with_bounds(geometry(), request, bounds, limits(), supplied), original);
    EXPECT_EQ(full.count, supplied.count);
    EXPECT_EQ(full.segment_end_s, supplied.segment_end_s);
    EXPECT_EQ(full.duration_s, supplied.duration_s);
    EXPECT_EQ(full.track_end_s, supplied.track_end_s);
    expect_bounds_equal(full.envelope, supplied.envelope);
    for (std::size_t i = 0U; i < kMaximumTrajectorySegments; ++i) {
      expect_bounds_equal(full.remaining[i], supplied.remaining[i]);
      expect_bounds_equal(full.segments[i].envelope, supplied.segments[i].envelope);
    }
    for (unsigned int i = 0U; i < 200U; ++i) {
      const Phase phase{full.duration_s * (static_cast<double>(i) / 199.0)};
      Sample first{}, second{};
      ASSERT_TRUE(sample_trajectory(full, phase, first));
      ASSERT_TRUE(sample_trajectory(supplied, phase, second));
      expect_samples_equal(first, second);
    }
  }
}

TEST(CoordinatedTrajectory, ExternalBoundsAreCheckedAndFailurePreservesOutput)
{
  const auto request = curved_request();
  Trajectory full{};
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), full), BuildStatus::ready);
  const std::array<BuildStatus, 6> expected{
    {BuildStatus::dynamic_limit, BuildStatus::steering_limit, BuildStatus::invalid_input,
     BuildStatus::outside_stop_domain, BuildStatus::dynamic_limit, BuildStatus::dynamic_limit}};
  for (std::size_t trial = 0U; trial < expected.size(); ++trial) {
    std::array<ReferenceBounds, kMaximumTrajectorySegments> bounds{};
    for (std::size_t i = 0U; i < full.count; ++i) {
      bounds[i] = full.segments[i].envelope;
    }
    auto & module = bounds[0].modules[0];
    if (trial == 0U) {
      module.steering_derivatives[0] = limits().modules[0].steering_speed * 2.0;
    }
    if (trial == 1U) {
      module.maximum_angle = geometry().steering[0].maximum_rad + 1.0;
    }
    if (trial == 2U) {
      bounds[0].equivalent[1] = std::numeric_limits<double>::quiet_NaN();
    }
    if (trial == 3U) {
      module.steering_derivatives[2] = limits().modules[0].steering_braking_jerk;
    }
    if (trial == 4U) {
      module.minimum_angle = module.maximum_angle + 0.01;
    }
    if (trial == 5U) {
      bounds[0].planar[2] = -1.0;
    }
    Trajectory output = full;
    output.duration_s = 123.0;
    EXPECT_EQ(
      admit_trajectory_with_bounds(geometry(), request, bounds, limits(), output), expected[trial]);
    EXPECT_EQ(output.duration_s, 123.0);
    EXPECT_EQ(output.count, full.count);
    expect_bounds_equal(output.envelope, full.envelope);
  }
}

// Opt-in measurement; no timing threshold is a test assertion.
void admission_timing()
{
  std::vector<TrajectoryRequest> requests;
  equivalence_requests(requests);
  ASSERT_EQ(requests.size(), 50U);
  double full_sum = 0.0, full_max = 0.0, supplied_sum = 0.0, supplied_max = 0.0;
  for (const auto & request : requests) {
    Trajectory full{}, supplied{};
    const auto start = std::chrono::steady_clock::now();
    ASSERT_EQ(admit_trajectory(geometry(), request, limits(), full), BuildStatus::ready);
    const double full_us =
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    std::array<ReferenceBounds, kMaximumTrajectorySegments> bounds{};
    for (std::size_t i = 0U; i < full.count; ++i) {
      bounds[i] = full.segments[i].envelope;
    }
    const auto supplied_start = std::chrono::steady_clock::now();
    ASSERT_EQ(
      admit_trajectory_with_bounds(geometry(), request, bounds, limits(), supplied),
      BuildStatus::ready);
    const double supplied_us =
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - supplied_start)
        .count();
    full_sum += full_us;
    full_max = std::max(full_max, full_us);
    supplied_sum += supplied_us;
    supplied_max = std::max(supplied_max, supplied_us);
  }
  std::cout << "admission timing us: full mean=" << full_sum / 50.0 << " max=" << full_max
            << "; supplied mean=" << supplied_sum / 50.0 << " max=" << supplied_max << '\n';
}

TEST(CoordinatedTrajectory, MonitoringHasNoFalsePositivesForAdmissionCorpus)
{
  std::vector<TrajectoryRequest> requests;
  equivalence_requests(requests);
  ASSERT_EQ(requests.size(), 50U);
  for (std::size_t trial = 0U; trial < requests.size(); ++trial) {
    SCOPED_TRACE(trial);
    Trajectory trajectory{};
    ASSERT_EQ(
      admit_trajectory(geometry(), requests[trial], limits(), trajectory), BuildStatus::ready);
    for (unsigned int i = 0U; i < 1000U; ++i) {
      const double phase = trajectory.duration_s * (static_cast<double>(i) / 999.0);
      SCOPED_TRACE(phase);
      std::size_t index = kMaximumTrajectorySegments;
      ASSERT_TRUE(trajectory_segment_index(trajectory, phase, index));
      ASSERT_LT(index, trajectory.count);
      Sample sample{};
      ASSERT_TRUE(sample_trajectory(trajectory, Phase{phase}, sample));
      ASSERT_TRUE(sample_within_bounds(sample, trajectory.segments[index].envelope));
    }
  }
}

TEST(CoordinatedTrajectory, MonitoringDetectsUnderstatedSteeringRate)
{
  Trajectory trajectory{};
  ASSERT_EQ(
    admit_trajectory(geometry(), curved_request(), limits(), trajectory), BuildStatus::ready);
  Sample sample{};
  ASSERT_TRUE(sample_trajectory(trajectory, Phase{0.5}, sample));
  std::size_t index = kMaximumTrajectorySegments;
  ASSERT_TRUE(trajectory_segment_index(trajectory, 0.5, index));
  auto bounds = trajectory.segments[index].envelope;
  ASSERT_TRUE(sample_within_bounds(sample, bounds));
  ASSERT_GT(std::abs(sample.steering_rate[0]), 1e-6);
  bounds.modules[0].steering_derivatives[0] = std::abs(sample.steering_rate[0]) / 2.0;
  EXPECT_FALSE(sample_within_bounds(sample, bounds));
}

TEST(CoordinatedTrajectory, SegmentIndexUsesNextSegmentAtSeamAndRejectsInvalidPhase)
{
  Trajectory trajectory{};
  ASSERT_EQ(
    admit_trajectory(geometry(), curved_request(), limits(), trajectory), BuildStatus::ready);
  std::size_t index = 99U;
  ASSERT_TRUE(trajectory_segment_index(trajectory, 0.0, index));
  EXPECT_EQ(index, 0U);
  ASSERT_TRUE(trajectory_segment_index(trajectory, trajectory.segment_end_s[0], index));
  EXPECT_EQ(index, 1U);
  ASSERT_TRUE(trajectory_segment_index(trajectory, trajectory.duration_s, index));
  EXPECT_EQ(index, 1U);
  EXPECT_FALSE(trajectory_segment_index(trajectory, -1.0, index));
  EXPECT_FALSE(trajectory_segment_index(trajectory, trajectory.duration_s + 0.1, index));
  EXPECT_FALSE(
    trajectory_segment_index(trajectory, std::numeric_limits<double>::quiet_NaN(), index));
  EXPECT_EQ(index, 1U);
}

}  // namespace
}  // namespace ctrl_swerve::coordinated
