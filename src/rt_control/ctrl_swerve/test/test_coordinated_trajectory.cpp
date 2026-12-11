#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "ctrl_swerve/coordinated_trajectory.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{
// Synthetic geometry and limits, not hardware calibration.
Geometry geometry()
{
  Geometry result{};
  result.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : result.steering) {angle = {-4.0, 4.0, 0.0, 0.0};}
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
  for (auto & module : result.modules) {module = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};}
  return result;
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
    const double ddx = 2.0 * (c[0][2] - p.y * c[2][2]) /
      segment.duration_s / segment.duration_s;
    const double ddy = 2.0 * (c[1][2] + p.x * c[2][2]) /
      segment.duration_s / segment.duration_s;
    if (x == 0.0 && y == 0.0) {continue;}
    const double norm2 = x * x + y * y;
    segment.steering_angle[i] = std::atan2(y, x);
    segment.steering_rate[i] = (x * dy - y * dx) / norm2;
    segment.steering_acceleration[i] = (x * ddy - y * ddx) / norm2 -
      2.0 * segment.steering_rate[i] * (x * dx + y * dy) / norm2;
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
  EXPECT_LE(std::hypot(std::hypot(sample.jerk[0], sample.jerk[1]), 0.5 * sample.jerk[2]),
    cap.equivalent_jerk + 1e-10);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto p = model.locations[i];
    const auto & m = cap.modules[i];
    EXPECT_NEAR(sample.wheel_speed[i] * std::cos(sample.steering_angle[i]),
      sample.velocity[0] - p.y * sample.velocity[2], 1e-12);
    EXPECT_NEAR(sample.wheel_speed[i] * std::sin(sample.steering_angle[i]),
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
    EXPECT_EQ(trajectory.segments[i].velocity_coefficients, request.segments[i].velocity_coefficients);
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
        second += static_cast<double>(j * (j - 1U)) * p[j] *
          std::pow(u, static_cast<int>(j - 2U)) / 16.0;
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

TEST(CoordinatedTrajectory, RejectsBodyAndSteeringSeamDiscontinuities)
{
  for (unsigned int derivative = 0; derivative < 3U; ++derivative) {
    auto request = curved_request();
    request.segments[1].velocity_coefficients[0][derivative] += 0.001;
    seed_moving(request.segments[1]);
    Trajectory output{};
    output.duration_s = 123.0;
    EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::needs_reorientation);
    EXPECT_DOUBLE_EQ(output.duration_s, 123.0);
    EXPECT_EQ(output.count, 0U);
  }
  for (unsigned int derivative = 0; derivative < 3U; ++derivative) {
    auto request = curved_request();
    auto & segment = request.segments[1];
    if (derivative == 0U) {segment.steering_angle[0] += kPi;}
    if (derivative == 1U) {segment.steering_rate[0] += 0.001;}
    if (derivative == 2U) {segment.steering_acceleration[0] += 0.001;}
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
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), output), BuildStatus::outside_stop_domain);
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
    EXPECT_EQ(admit_polynomial_reference(geometry(), segment, cap, output),
      BuildStatus::dynamic_limit);
    EXPECT_EQ(output.duration_s, 123.0);
    // It is geometrically valid and stoppable under the larger braking capability. That
    // capability must never authorize the same derivatives during ordinary TRACK.
    ASSERT_EQ(admit_polynomial_reference(geometry(), segment, braking_limits(cap), output),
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
    ASSERT_TRUE(sample_stop(reference, *stopping.stop, stopping.stop->duration_s * k / 100.0,
      sample));
    peak = std::max(peak, std::abs(sample.acceleration[0]));
  }
  EXPECT_GT(peak, cap.linear_acceleration);
  EXPECT_LE(peak, cap.linear_deceleration + 1e-10);
}

TEST(CoordinatedTrajectory, StopsAcrossSeamWithOnePhaseAndTrueTerminalRest)
{
  Trajectory trajectory{};
  ASSERT_EQ(admit_trajectory(geometry(), curved_request(), limits(), trajectory), BuildStatus::ready);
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
    ASSERT_TRUE(sample_trajectory_stop(trajectory, *stopping.stop,
      stopping.stop->duration_s * n / 100.0, sample));
    expect_coherent_and_bounded(sample);
  }
  Sample terminal{}, held{};
  ASSERT_TRUE(sample_trajectory_stop(trajectory, *stopping.stop, stopping.stop->duration_s, terminal));
  ASSERT_TRUE(sample_trajectory_stop(trajectory, *stopping.stop, stopping.stop->duration_s + 1.0, held));
  EXPECT_EQ(terminal.velocity, BodyVector{});
  EXPECT_EQ(terminal.acceleration, BodyVector{});
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_DOUBLE_EQ(terminal.wheel_speed[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.wheel_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_rate[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(terminal.steering_angle[i], held.steering_angle[i]);
  }
  EXPECT_EQ(begin_trajectory_stop(trajectory, trajectory.track_end_s, limits()).status, StopStatus::ready);
  EXPECT_EQ(begin_trajectory_stop(trajectory, trajectory.duration_s, limits()).status,
    StopStatus::outside_stop_domain);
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
  EXPECT_EQ(admit_trajectory(geometry(), request, limits(), trajectory), BuildStatus::needs_reorientation);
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
  EXPECT_EQ(admit_polynomial_reference(geometry(), request.segments[0], limits(), reference),
    BuildStatus::invalid_input);
  EXPECT_DOUBLE_EQ(reference.duration_s, 123.0);
}

TEST(CoordinatedTrajectory, AdmitsMaximumBoundedSegmentCountAndStationaryStop)
{
  TrajectoryRequest request{};
  request.count = kMaximumTrajectorySegments;
  request.track_end_s = 16.0;
  for (auto & segment : request.segments) {segment.duration_s = 1.0;}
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
}  // namespace
}  // namespace ctrl_swerve::coordinated
