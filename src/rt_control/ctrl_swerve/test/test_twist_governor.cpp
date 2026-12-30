#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "ctrl_swerve/twist_governor.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{
constexpr double kDeg = kPi / 180.0;

// Synthetic values shaped like the Advantech chassis; not a calibration or capability record.
Geometry geometry()
{
  Geometry result;
  result.locations = {{{0.305, 0.305}, {0.305, -0.305}, {-0.305, 0.305}, {-0.305, -0.305}}};
  for (auto & angle : result.steering) {
    angle = {-120.0 * kDeg, 120.0 * kDeg, 0.0, 0.0};
  }
  return result;
}

// The governed profile (user-approved 2026-12-02/03 values); synthetic otherwise.
Limits limits()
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

// Every sample must be one rigid motion within every configured bound.
void expect_admissible(const Sample & s)
{
  const auto model = geometry();
  const auto cap = limits();
  constexpr double tol = 1e-7;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    SCOPED_TRACE(i);
    const auto p = model.locations[i];
    EXPECT_NEAR(
      s.wheel_speed[i] * std::cos(s.steering_angle[i]), s.velocity[0] - s.velocity[2] * p.y, 1e-9);
    EXPECT_NEAR(
      s.wheel_speed[i] * std::sin(s.steering_angle[i]), s.velocity[1] + s.velocity[2] * p.x, 1e-9);
    EXPECT_GE(s.steering_angle[i], model.steering[i].minimum_rad - tol);
    EXPECT_LE(s.steering_angle[i], model.steering[i].maximum_rad + tol);
    const auto & m = cap.modules[i];
    EXPECT_LE(std::abs(s.steering_rate[i]), m.steering_speed + tol);
    // Stops may use the steering braking bounds; transitions are checked against the ordinary
    // bounds where it matters (synchronized steering below).
    EXPECT_LE(std::abs(s.steering_acceleration[i]), m.steering_braking_acceleration + tol);
    EXPECT_LE(std::abs(s.steering_jerk[i]), m.steering_braking_jerk + tol);
    EXPECT_LE(std::abs(s.wheel_speed[i]), m.wheel_speed + tol);
    EXPECT_LE(std::abs(s.wheel_acceleration[i]), m.wheel_acceleration + tol);
  }
  const double planar = std::hypot(s.velocity[0], s.velocity[1]);
  EXPECT_LE(planar, cap.linear_speed + tol);
  EXPECT_LE(std::abs(s.velocity[2]), cap.angular_speed + tol);
  // Braking may use the deceleration bound; accelerating transitions are checked separately.
  EXPECT_LE(std::hypot(s.acceleration[0], s.acceleration[1]), cap.linear_deceleration + tol);
  EXPECT_LE(std::abs(s.acceleration[2]), cap.angular_acceleration + tol);
  EXPECT_LE(planar * std::abs(s.velocity[2]), cap.centripetal_acceleration + tol);
}

void expect_plan_admissible(const TransitionPlan & plan, double horizon_s)
{
  for (int n = 0; n <= 2000; ++n) {
    Sample s;
    ASSERT_TRUE(sample_plan(plan, horizon_s * n / 2000.0, s));
    expect_admissible(s);
  }
}

void expect_close(const Sample & a, const Sample & b, double tol)
{
  for (std::size_t k = 0; k < 3; ++k) {
    EXPECT_NEAR(a.velocity[k], b.velocity[k], tol);
    EXPECT_NEAR(a.acceleration[k], b.acceleration[k], 10.0 * tol);
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    EXPECT_NEAR(a.steering_angle[i], b.steering_angle[i], tol);
    EXPECT_NEAR(a.steering_rate[i], b.steering_rate[i], 10.0 * tol);
    EXPECT_NEAR(a.wheel_speed[i], b.wheel_speed[i], tol);
  }
}

TransitionPlan from_rest(const std::array<double, 4> & angles, const BodyVector & target)
{
  TransitionPlan plan;
  EXPECT_EQ(
    plan_from_rest(geometry(), limits(), angles, target, GovernorOptions{}, plan),
    TransitionStatus::ready);
  return plan;
}

TEST(TwistGovernor, SteeringShapeMatchesRestToRestTimeAndBounds)
{
  SteeringShape shape;
  ASSERT_TRUE(build_steering_shape(45.0 * kDeg, 90.0 * kDeg, 180.0 * kDeg, 500.0 * kDeg, shape));
  EXPECT_NEAR(shape.total_s, 1.42, 0.01);
  ASSERT_TRUE(build_steering_shape(45.0 * kDeg, 90.0 * kDeg, 180.0 * kDeg, 100.0 * kDeg, shape));
  EXPECT_NEAR(shape.total_s, 2.43, 0.01);
  ASSERT_TRUE(build_steering_shape(180.0 * kDeg, 90.0 * kDeg, 180.0 * kDeg, 500.0 * kDeg, shape));
  EXPECT_NEAR(shape.total_s, 2.86, 0.01);
  EXPECT_FALSE(build_steering_shape(-1.0, 1.0, 1.0, 1.0, shape));
}

TEST(TwistGovernor, RestToCrabSteersAllWheelsTogetherThenStartsCoherently)
{
  const auto plan = from_rest({}, {0.0, 0.3, 0.0});
  EXPECT_EQ(plan.strategy, TransitionStrategy::steer_restart);
  ASSERT_TRUE(plan.has_steer);
  EXPECT_NEAR(plan.steer.distance_rad, 90.0 * kDeg, 1e-12);
  // With 270 deg/s^2 / 900 deg/s^3 steering braking headroom the synchronized steering uses
  // the full 60 deg/s, 180 deg/s^2, 450 deg/s^3 (2.23 s for 90 deg) instead of backing off.
  SteeringShape full;
  ASSERT_TRUE(build_steering_shape(90.0 * kDeg, 60.0 * kDeg, 180.0 * kDeg, 450.0 * kDeg, full));
  EXPECT_NEAR(plan.steer.total_s, full.total_s, 1e-3);  // limits are kept 1e-4 inside
  EXPECT_NEAR(full.total_s, 2.23, 0.01);
  expect_plan_admissible(plan, plan.time_to_target_s + 1.0);
  for (int n = 0; n <= 1000; ++n) {
    Sample s;
    ASSERT_TRUE(sample_plan(plan, plan.steer.total_s * n / 1000.0, s));
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_LE(std::abs(s.steering_acceleration[i]), 180.0 * kDeg + 1e-7);
      EXPECT_LE(std::abs(s.steering_jerk[i]), 450.0 * kDeg + 1e-7);
    }
  }
  // During steering no wheel rolls; afterwards the body reaches the requested twist.
  Sample mid, end;
  ASSERT_TRUE(sample_plan(plan, 0.5 * plan.steer.total_s, mid));
  for (double speed : mid.wheel_speed) {
    EXPECT_EQ(speed, 0.0);
  }
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s, end));
  EXPECT_NEAR(end.velocity[1], 0.3, 1e-9);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(std::abs(end.steering_angle[i]), 90.0 * kDeg, 1e-9);
  }
}

TEST(TwistGovernor, ReverseUsesSignedSpeedInsteadOfHalfTurn)
{
  const auto plan = from_rest({}, {-0.3, 0.0, 0.0});
  EXPECT_FALSE(plan.has_steer);
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
  Sample end;
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s, end));
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(end.steering_angle[i], 0.0);
    EXPECT_NEAR(end.wheel_speed[i], -0.3, 1e-9);
  }
}

TEST(TwistGovernor, BranchChoiceKeepsLimitClearanceAndAvoidsLongTurns)
{
  // Wheels near the +120 deg edge requesting a heading of +100 deg: the -80 deg equivalent is
  // 190 deg away, so the near branch must be kept. A target at -110 deg from 110 deg, however,
  // must flip to +70 deg (40 deg) rather than sweep 220 deg.
  auto plan = from_rest(
    {110.0 * kDeg, 110.0 * kDeg, 110.0 * kDeg, 110.0 * kDeg},
    {0.3 * std::cos(100.0 * kDeg), 0.3 * std::sin(100.0 * kDeg), 0.0});
  EXPECT_NEAR(plan.steer.distance_rad, 10.0 * kDeg, 1e-9);
  plan = from_rest(
    {110.0 * kDeg, 110.0 * kDeg, 110.0 * kDeg, 110.0 * kDeg},
    {0.3 * std::cos(-110.0 * kDeg), 0.3 * std::sin(-110.0 * kDeg), 0.0});
  EXPECT_NEAR(plan.steer.distance_rad, 40.0 * kDeg, 1e-9);
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
  // An exact tie (from 0 deg to a +-90 deg crab) resolves deterministically.
  const auto a = from_rest({}, {0.0, -0.3, 0.0});
  const auto b = from_rest({}, {0.0, -0.3, 0.0});
  EXPECT_NEAR(a.steer.distance_rad, 90.0 * kDeg, 1e-12);
  EXPECT_EQ(a.steer_ratio, b.steer_ratio);
  // The published rule: stationary wheels keep their heading; invalid input changes nothing.
  double chosen = 7.0;
  EXPECT_TRUE(restart_heading(geometry().steering[0], 0.3, 0.0, 0.0, 0.05, chosen));
  EXPECT_EQ(chosen, 0.3);
  chosen = 7.0;
  EXPECT_FALSE(restart_heading(
    geometry().steering[0], 0.0, std::numeric_limits<double>::quiet_NaN(), 1.0, 0.05, chosen));
  EXPECT_EQ(chosen, 7.0);
}

TEST(TwistGovernor, MovingCurveChangeIsDirectAndContinuous)
{
  const auto start = from_rest({}, {0.3, 0.0, 0.0});
  const auto & active = start.motion;
  const double phase = active.track_end_s;
  TransitionPlan plan;
  ASSERT_EQ(
    plan_from_motion(geometry(), limits(), active, phase, {0.3, 0.0, 0.2}, GovernorOptions{}, plan),
    TransitionStatus::ready);
  EXPECT_EQ(plan.strategy, TransitionStrategy::direct);
  Sample before, after;
  ASSERT_TRUE(sample_trajectory(active, Phase{phase}, before));
  ASSERT_TRUE(sample_plan(plan, 0.0, after));
  expect_close(before, after, 1e-9);
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
  Sample end;
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s, end));
  EXPECT_NEAR(end.velocity[2], 0.2, 1e-9);
}

TEST(TwistGovernor, StraightStartsAndStopsUseTheJerkLimitedSCurve)
{
  // Rest to 1.2 m/s: a quintic needed 5.05 s; the physical S-curve bound is
  // 1.2 / 0.5 + 0.5 / 1.0 = 2.9 s (the target is kept 1e-4 inside the speed bound).
  const auto start = from_rest({}, {1.2, 0.0, 0.0});
  EXPECT_EQ(start.motion.count, 4U);  // three constant-jerk phases and the hold
  EXPECT_LT(start.time_to_target_s, 3.2);
  EXPECT_GE(start.time_to_target_s, 2.9 - 1e-3);
  expect_plan_admissible(start, start.time_to_target_s + 1.0);
  double peak = 0.0;
  for (int n = 0; n <= 2000; ++n) {
    Sample s;
    ASSERT_TRUE(sample_plan(start, start.time_to_target_s * n / 2000.0, s));
    peak = std::max(peak, std::abs(s.acceleration[0]));
    for (double angle : s.steering_angle) {
      EXPECT_EQ(angle, 0.0);
    }
  }
  EXPECT_LE(peak, limits().linear_acceleration + 1e-9);
  EXPECT_GT(peak, 0.5 * limits().linear_acceleration);
  // A planned stop along the same line is an S-curve too, braking at up to 1.0 m/s^2.
  TransitionPlan stop;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {}, GovernorOptions{}, stop),
    TransitionStatus::ready);
  EXPECT_LT(stop.time_to_target_s, 3.0);
  expect_plan_admissible(stop, stop.time_to_target_s + 0.5);
  Sample end;
  ASSERT_TRUE(sample_plan(stop, stop.time_to_target_s + 0.5, end));
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(end.wheel_speed[i], 0.0);
  }
  // A target on a different instantaneous centre still gets a smooth quintic.
  TransitionPlan curve;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {1.0, 0.0, 0.3},
      GovernorOptions{}, curve),
    TransitionStatus::ready);
  EXPECT_EQ(curve.motion.count, 2U);
  expect_plan_admissible(curve, curve.time_to_target_s + 0.5);
}

TEST(TwistGovernor, ForwardToCrabNeverDragsWheelsSideways)
{
  const auto start = from_rest({}, {0.4, 0.0, 0.0});
  TransitionPlan plan;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {0.0, 0.4, 0.0},
      GovernorOptions{}, plan),
    TransitionStatus::ready);
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
  Sample end;
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s, end));
  EXPECT_NEAR(end.velocity[0], 0.0, 1e-9);
  EXPECT_NEAR(end.velocity[1], 0.4, 1e-9);
}

TEST(TwistGovernor, ReversalWhileMovingStopsOrFlipsSignWithoutSteeringSweep)
{
  const auto start = from_rest({}, {0.4, 0.0, 0.0});
  TransitionPlan plan;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {-0.4, 0.0, 0.0},
      GovernorOptions{}, plan),
    TransitionStatus::ready);
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
  for (int n = 0; n <= 400; ++n) {
    Sample s;
    ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s * n / 400.0, s));
    for (double angle : s.steering_angle) {
      EXPECT_NEAR(angle, 0.0, 1e-12);
    }
  }
}

TEST(TwistGovernor, StopRequestBrakesOnCommonPhaseAndHolds)
{
  const auto start = from_rest({}, {0.3, 0.0, 0.2});
  TransitionPlan plan;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {}, GovernorOptions{}, plan),
    TransitionStatus::ready);
  // Either a direct common transition to zero or a common-phase brake; both stay bounded.
  EXPECT_LE(plan.time_to_target_s, 10.0);
  expect_plan_admissible(plan, plan.time_to_target_s + 1.0);
  Sample held;
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s + 5.0, held));
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(held.wheel_speed[i], 0.0);
    EXPECT_EQ(held.steering_rate[i], 0.0);
  }
}

TEST(TwistGovernor, EveryTransitionLeavesABoundedEmergencyStop)
{
  for (const BodyVector & target :
       {BodyVector{0.4, 0.0, 0.0}, BodyVector{0.0, 0.3, 0.0}, BodyVector{0.0, 0.0, 0.5},
        BodyVector{0.3, 0.0, 0.2}}) {
    const auto plan = from_rest({}, target);
    PlanStop stop;
    ASSERT_TRUE(begin_plan_stop(plan, plan.time_to_target_s, limits(), stop));
    EXPECT_TRUE(stop.braking);
    EXPECT_LE(stop.duration_s, GovernorOptions{}.maximum_stop_s);
  }
}

TEST(TwistGovernor, ReplanningWaitsForSteeringAndContinuesFromTheExactState)
{
  const auto crab = from_rest({}, {0.0, 0.3, 0.0});
  ASSERT_TRUE(crab.has_steer);
  const double mid = 0.5 * crab.steer.total_s;
  EXPECT_EQ(next_replan_s(crab, mid), crab.steer.total_s);
  TransitionPlan next;
  EXPECT_EQ(
    plan_from_plan(geometry(), limits(), crab, mid, {0.3, 0.0, 0.0}, GovernorOptions{}, next),
    TransitionStatus::invalid_input);
  // Inside the motion segment, branch anywhere; the new plan starts on the old state.
  const double t = crab.steer.total_s + 0.4 * crab.motion.track_end_s;
  ASSERT_EQ(next_replan_s(crab, t), t);
  ASSERT_EQ(
    plan_from_plan(geometry(), limits(), crab, t, {0.0, 0.3, 0.3}, GovernorOptions{}, next),
    TransitionStatus::ready);
  Sample before, after;
  ASSERT_TRUE(sample_plan(crab, t, before));
  ASSERT_TRUE(sample_plan(next, 0.0, after));
  expect_close(before, after, 1e-9);
}

TEST(TwistGovernor, EmergencyStopFinishesSteeringOrBrakesMotion)
{
  const auto crab = from_rest({}, {0.0, 0.3, 0.0});
  PlanStop stop;
  // Mid-steering: no wheel rolls, so steering completes and the plan ends there.
  ASSERT_TRUE(begin_plan_stop(crab, 0.25 * crab.steer.total_s, limits(), stop));
  EXPECT_FALSE(stop.braking);
  EXPECT_NEAR(stop.duration_s, 0.75 * crab.steer.total_s, 1e-12);
  Sample s;
  for (int n = 0; n <= 400; ++n) {
    ASSERT_TRUE(sample_plan_stop(crab, stop, (stop.duration_s + 1.0) * n / 400.0, s));
    expect_admissible(s);
    for (double speed : s.wheel_speed) {
      EXPECT_EQ(speed, 0.0);
    }
  }
  // While rolling: brake on the common phase and hold rest.
  const double t = crab.steer.total_s + crab.motion.track_end_s;
  ASSERT_TRUE(begin_plan_stop(crab, t, limits(), stop));
  EXPECT_TRUE(stop.braking);
  Sample first;
  ASSERT_TRUE(sample_plan(crab, t, s));
  ASSERT_TRUE(sample_plan_stop(crab, stop, 0.0, first));
  expect_close(s, first, 1e-9);
  for (int n = 0; n <= 400; ++n) {
    ASSERT_TRUE(sample_plan_stop(crab, stop, (stop.duration_s + 1.0) * n / 400.0, s));
    expect_admissible(s);
  }
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(s.wheel_speed[i], 0.0);
    EXPECT_EQ(s.velocity[i % 3], 0.0);
  }
}

TEST(TwistGovernor, SegmentBoundariesAreContinuous)
{
  const auto start = from_rest({}, {0.4, 0.0, 0.0});
  TransitionPlan plan;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {-0.1, 0.35, 0.0},
      GovernorOptions{}, plan),
    TransitionStatus::ready);
  std::array<double, 2> seams{};
  std::size_t count = 0;
  if (plan.has_stop) {
    seams[count++] = plan.stop.duration_s;
  }
  if (plan.has_steer) {
    seams[count++] = (plan.has_stop ? plan.stop.duration_s : 0.0) + plan.steer.total_s;
  }
  for (std::size_t k = 0; k < count; ++k) {
    Sample left, right;
    ASSERT_TRUE(sample_plan(plan, seams[k] - 1e-9, left));
    ASSERT_TRUE(sample_plan(plan, seams[k], right));
    expect_close(left, right, 1e-6);
  }
  expect_plan_admissible(plan, plan.time_to_target_s + 0.5);
}

TEST(TwistGovernor, PlanningIsDeterministic)
{
  const auto start = from_rest({}, {0.4, 0.0, 0.0});
  TransitionPlan a, b;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {0.2, -0.2, 0.3},
      GovernorOptions{}, a),
    TransitionStatus::ready);
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {0.2, -0.2, 0.3},
      GovernorOptions{}, b),
    TransitionStatus::ready);
  EXPECT_EQ(a.strategy, b.strategy);
  EXPECT_EQ(a.time_to_target_s, b.time_to_target_s);
  for (int n = 0; n <= 50; ++n) {
    Sample x, y;
    ASSERT_TRUE(sample_plan(a, a.time_to_target_s * n / 50.0, x));
    ASSERT_TRUE(sample_plan(b, b.time_to_target_s * n / 50.0, y));
    EXPECT_EQ(x.velocity, y.velocity);
    EXPECT_EQ(x.steering_angle, y.steering_angle);
  }
}

TEST(TwistGovernor, FastTurnIsSlowedAlongTheSamePathToBoundCentripetalAcceleration)
{
  // 1.2 m/s with 1 rad/s would put 1.2 m/s^2 centripetal and 1.54 m/s on the outer wheels.
  const BodyVector requested{1.2, 0.0, 1.0};
  const auto scaled = feasible_target(geometry(), limits(), requested);
  EXPECT_NEAR(scaled[2] / scaled[0], requested[2] / requested[0], 1e-12);  // same curvature
  EXPECT_LE(std::hypot(scaled[0], scaled[1]) * std::abs(scaled[2]), 0.5);
  EXPECT_GT(std::hypot(scaled[0], scaled[1]) * std::abs(scaled[2]), 0.5 * (1.0 - 2e-4));
  const auto plan = from_rest({}, requested);
  expect_plan_admissible(plan, plan.time_to_target_s + 1.0);
  Sample end;
  ASSERT_TRUE(sample_plan(plan, plan.time_to_target_s, end));
  for (std::size_t k = 0; k < 3; ++k) {
    EXPECT_NEAR(end.velocity[k], scaled[k], 1e-9);
  }
  // A target exactly on the speed bound is planned, not rejected by enclosure slack.
  EXPECT_GT(from_rest({}, {1.2, 0.0, 0.0}).time_to_target_s, 0.0);
  // A target inside every bound is never changed.
  EXPECT_EQ(
    feasible_target(geometry(), limits(), BodyVector{0.3, 0.1, 0.2}), (BodyVector{0.3, 0.1, 0.2}));
}

TEST(TwistGovernor, AccelerationUsesTheStartBoundAndBrakingTheDecelerationBound)
{
  const auto start = from_rest({}, {1.0, 0.0, 0.0});
  double peak = 0.0;
  for (int n = 0; n <= 2000; ++n) {
    Sample s;
    ASSERT_TRUE(sample_plan(start, start.time_to_target_s * n / 2000.0, s));
    peak = std::max(peak, std::hypot(s.acceleration[0], s.acceleration[1]));
  }
  EXPECT_LE(peak, limits().linear_acceleration + 1e-7);
  // The same stop with symmetric limits must be slower: braking really uses 1.0 m/s^2.
  auto symmetric = limits();
  symmetric.linear_deceleration = symmetric.linear_acceleration;
  TransitionPlan fast, slow;
  const double phase = start.motion.track_end_s;
  ASSERT_EQ(
    plan_from_motion(geometry(), limits(), start.motion, phase, {}, GovernorOptions{}, fast),
    TransitionStatus::ready);
  ASSERT_EQ(
    plan_from_motion(geometry(), symmetric, start.motion, phase, {}, GovernorOptions{}, slow),
    TransitionStatus::ready);
  EXPECT_LT(fast.time_to_target_s, slow.time_to_target_s);
  expect_plan_admissible(fast, fast.time_to_target_s + 0.5);
  // The RT emergency stop also brakes with the deceleration bound and stays bounded.
  PlanStop stop;
  ASSERT_TRUE(begin_plan_stop(start, start.time_to_target_s, limits(), stop));
  EXPECT_LE(stop.duration_s, GovernorOptions{}.maximum_stop_s);
}

// The exported REPLACE geometry is admitted by the driver and samples like the plan itself.
void expect_exported_plan_matches(const TransitionPlan & plan)
{
  TrajectoryRequest request;
  ASSERT_TRUE(export_request(geometry(), limits(), plan, 1.0, request));
  EXPECT_NEAR(request.track_end_s, plan.time_to_target_s + 1.0, 1e-9);
  Trajectory admitted;
  ASSERT_EQ(admit_trajectory(geometry(), request, limits(), admitted), BuildStatus::ready);
  for (int n = 0; n <= 1000; ++n) {
    const double t = request.track_end_s * n / 1000.0;
    Sample expected, actual;
    ASSERT_TRUE(sample_plan(plan, t, expected));
    ASSERT_TRUE(sample_trajectory(admitted, Phase{t}, actual));
    const auto cap = limits();
    EXPECT_LE(
      std::hypot(actual.acceleration[0], actual.acceleration[1]), cap.linear_acceleration + 1e-8);
    EXPECT_LE(
      std::hypot(
        std::hypot(actual.jerk[0], actual.jerk[1]), std::hypot(0.305, 0.305) * actual.jerk[2]),
      cap.equivalent_jerk + 1e-8);
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_LE(
        std::abs(actual.steering_acceleration[i]), cap.modules[i].steering_acceleration + 1e-8);
      EXPECT_LE(std::abs(actual.steering_jerk[i]), cap.modules[i].steering_jerk + 1e-8);
    }
    for (std::size_t k = 0; k < 3; ++k) {
      ASSERT_NEAR(actual.velocity[k], expected.velocity[k], 1e-9) << t;
      ASSERT_NEAR(actual.acceleration[k], expected.acceleration[k], 1e-8) << t;
    }
    for (std::size_t i = 0; i < 4; ++i) {
      ASSERT_NEAR(actual.steering_angle[i], expected.steering_angle[i], 1e-9) << t;
      ASSERT_NEAR(actual.steering_rate[i], expected.steering_rate[i], 1e-8) << t;
      ASSERT_NEAR(actual.wheel_speed[i], expected.wheel_speed[i], 1e-9) << t;
    }
  }
  // The RT stop law is available from every tracked point of the admitted request.
  for (int n = 0; n <= 50; ++n) {
    const double t = request.track_end_s * n / 50.0;
    EXPECT_TRUE(begin_trajectory_stop(admitted, t, limits()).stop) << t;
  }
}

TEST(TwistGovernor, ExportedSteerAndRestartIsAdmittedAndSamplesIdentically)
{
  const auto crab = from_rest({}, {0.0, 0.5, 0.0});
  ASSERT_TRUE(crab.has_steer);
  expect_exported_plan_matches(crab);
  TrajectoryRequest request;
  ASSERT_TRUE(export_request(geometry(), limits(), crab, 1.0, request));
  EXPECT_EQ(request.segments[0].kind, PolynomialSegment::Kind::steer);
  for (const auto & p : request.segments[0].velocity_coefficients) {
    for (double c : p) {
      EXPECT_EQ(c, 0.0);
    }  // no wheel rolls while steering
  }
}

TEST(TwistGovernor, ExportedSCurveWithJerkStepsIsAdmitted)
{
  const auto start = from_rest({}, {1.2, 0.0, 0.0});
  ASSERT_EQ(start.motion.count, 4U);
  expect_exported_plan_matches(start);
  // A moving branch (direct S-curve to a lower speed) exports from its own time zero.
  TransitionPlan slower;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {0.6, 0.0, 0.0},
      GovernorOptions{}, slower),
    TransitionStatus::ready);
  expect_exported_plan_matches(slower);
  // A plan that begins with a common-phase stop is sent as STOP, not as REPLACE geometry.
  TransitionPlan crab;
  ASSERT_EQ(
    plan_from_motion(
      geometry(), limits(), start.motion, start.motion.track_end_s, {0.0, 0.5, 0.0},
      GovernorOptions{}, crab),
    TransitionStatus::ready);
  TrajectoryRequest request;
  EXPECT_EQ(export_request(geometry(), limits(), crab, 1.0, request), !crab.has_stop);
}

TEST(TwistGovernor, SteerSegmentsCannotRollWheelsAndMotionSegmentsCannotSteerFreely)
{
  const auto crab = from_rest({}, {0.0, 0.5, 0.0});
  TrajectoryRequest request;
  ASSERT_TRUE(export_request(geometry(), limits(), crab, 1.0, request));
  Reference reference;
  auto rolling = request.segments[0];
  rolling.velocity_coefficients[0][0] = 0.01;
  EXPECT_EQ(
    admit_polynomial_reference(geometry(), rolling, limits(), reference),
    BuildStatus::invalid_input);
  auto motion = request.segments[request.count - 1U];
  motion.steering_coefficients[0][1] = 0.01;
  EXPECT_EQ(
    admit_polynomial_reference(geometry(), motion, limits(), reference),
    BuildStatus::invalid_input);
  // Steering beyond the commandable range is a steering-limit rejection, not a clamp.
  auto beyond = request.segments[0];
  beyond.steering_coefficients[0][1] = 5.0;
  EXPECT_NE(
    admit_polynomial_reference(geometry(), beyond, limits(), reference), BuildStatus::ready);
}

TEST(TwistGovernor, InvalidInputsLeaveOutputUnchanged)
{
  TransitionPlan plan;
  plan.time_to_target_s = 123.0;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    plan_from_rest(geometry(), limits(), {}, {nan, 0.0, 0.0}, GovernorOptions{}, plan),
    TransitionStatus::invalid_input);
  EXPECT_EQ(
    plan_from_rest(
      geometry(), limits(), {3.0, 0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, GovernorOptions{}, plan),
    TransitionStatus::invalid_input);
  auto cap = limits();
  cap.modules[1].steering_jerk = 0.0;
  EXPECT_NE(
    plan_from_rest(geometry(), cap, {}, {0.0, 0.2, 0.0}, GovernorOptions{}, plan),
    TransitionStatus::ready);
  EXPECT_EQ(plan.time_to_target_s, 123.0);
  Sample s;
  s.velocity = {7.0, 7.0, 7.0};
  EXPECT_FALSE(sample_plan(plan, -1.0, s));
  EXPECT_EQ(s.velocity, (BodyVector{7.0, 7.0, 7.0}));
}
}  // namespace
}  // namespace ctrl_swerve::coordinated
