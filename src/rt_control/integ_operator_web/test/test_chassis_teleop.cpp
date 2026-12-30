// Manual-driving plans checked by the production admission and executor of ctrl_swerve.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "chassis_teleop.hpp"
#include "ctrl_swerve/chassis_trajectory_admission.hpp"

using namespace ctrl_swerve;  // NOLINT

namespace
{
constexpr double kHorizon = 0.6;
constexpr std::int64_t kMs = 1'000'000;

struct Gear
{
  double v, w, a, wa, j, c, ws, sr, sa, sj;
};
const Gear kGears[] = {
  {0.6, 0.75, 0.125, 0.5, 0.5, 0.125, 0.6, 0.5235987755982988, 0.7853981633974483,
   0.9817477042468103},
  {0.8, 1.0, 0.222222222222, 0.666666666667, 1.185185185185, 0.222222222222, 0.8,
   0.6981317007977318, 1.3962634015954636, 2.327105669325191},
  {1.0, 1.25, 0.347222222222, 0.833333333333, 2.314814814815, 0.347222222222, 1.0,
   0.8726646259971648, 2.181661564992912, 4.545128260402482},
  {1.2, 1.5, 0.5, 1.0, 4.0, 0.5, 1.2, 1.0471975511965976, 3.141592653589793, 7.853981633974483}};

TeleopConfiguration configuration(const Gear & g)
{
  TeleopConfiguration c{};
  const double x[] = {0.35, 0.35, -0.35, -0.35}, y[] = {0.25, -0.25, 0.25, -0.25};
  for (int i = 0; i < 4; ++i) {
    c.module_x[i] = x[i];
    c.module_y[i] = y[i];
    c.steering_min[i] = -1.9;
    c.steering_max[i] = 1.9;
    c.steering_rate[i] = g.sr;
    c.steering_acceleration[i] = g.sa;
    c.steering_jerk[i] = g.sj;
    c.wheel_speed[i] = g.ws;
    c.wheel_acceleration[i] = 2.0;
    c.steering_braking_acceleration[i] = 4.71238898038469;
    c.steering_braking_jerk[i] = 15.707963267948966;
  }
  c.linear_speed = g.v;
  c.angular_speed = g.w;
  c.linear_acceleration = g.a;
  c.angular_acceleration = g.wa;
  c.equivalent_jerk = g.j;
  c.linear_deceleration = 1.5;
  c.braking_jerk = 6.0;
  c.centripetal_acceleration = g.c;
  return c;
}

// The receiving side: admission, installation and execution exactly as in the controller.
struct Chassis
{
  coordinated::Limits limits{};
  ChassisAdmissionConfig config{};
  std::unique_ptr<ChassisTrajectoryExecutor> executor;
  std::unique_ptr<ChassisTrajectoryAdmission> admission;
  std::int64_t now{1'000'000'000};
  std::uint64_t sequence{0U};
  ChassisTrajectoryStateView view{};
  double peak_acceleration{0.0};
  coordinated::BodyVector last{};

  explicit Chassis(const TeleopConfiguration & c)
  {
    for (std::size_t i = 0; i < 4U; ++i) {
      config.geometry.locations[i] = {c.module_x[i], c.module_y[i]};
      // Deliberately split into a range and a margin, as on the machine.
      config.geometry.steering[i] = {
        c.steering_min[i] - 0.05, c.steering_max[i] + 0.05, 0.05, 0.01};
      limits.modules[i] = {c.steering_rate[i],        c.steering_acceleration[i],
                           c.steering_jerk[i],        c.wheel_speed[i],
                           c.wheel_acceleration[i],   c.steering_braking_acceleration[i],
                           c.steering_braking_jerk[i]};
    }
    limits.linear_speed = c.linear_speed;
    limits.angular_speed = c.angular_speed;
    limits.linear_acceleration = c.linear_acceleration;
    limits.angular_acceleration = c.angular_acceleration;
    limits.equivalent_jerk = c.equivalent_jerk;
    limits.linear_deceleration = c.linear_deceleration;
    limits.braking_jerk = c.braking_jerk;
    limits.centripetal_acceleration = c.centripetal_acceleration;
    config.limits = limits;
    config.session.fill(7U);
    config.handoff_lead_ns = 200 * kMs;
    config.max_state_age_ns = 200 * kMs;
    config.clock_jump_tolerance_ns = 200 * kMs;
    config.handoff_margin_s = 0.002;
    executor = std::make_unique<ChassisTrajectoryExecutor>(limits, 0.002);
    executor->reset(1U, {0.0, 0.0, 0.0, 0.0});
    admission = std::make_unique<ChassisTrajectoryAdmission>(*executor, config);
    run(5);
  }
  void run(int milliseconds)
  {
    for (int i = 0; i < milliseconds; ++i) {
      now += kMs;
      view = executor->step(now, true);
      ASSERT_NE(view.progress.state, ChassisTrajectoryState::fault);
      const auto & v = view.reference.velocity;
      peak_acceleration =
        std::max(peak_acceleration, std::hypot(v[0] - last[0], v[1] - last[1]) / 0.001);
      last = v;
    }
  }
  // HOLDING also covers the wait before an installed first handoff.
  bool stopped() const
  {
    return view.progress.state == ChassisTrajectoryState::holding &&
           view.progress.timeline_revision == 0U;
  }
  AdmissionResult replace(const TeleopRequest & in, std::int64_t from)
  {
    ChassisTrajectoryRequest r{};
    r.session = config.session;
    r.epoch = view.progress.epoch;
    if (admission->consumed_epoch() != r.epoch) {
      sequence = 0U;
    }
    r.sequence = ++sequence;
    r.base_revision = view.progress.timeline_revision;
    r.limits_version = admission->limits_version();
    r.replace_from_ros_ns = from;
    r.trajectory.count = in.count;
    r.trajectory.track_end_s = in.track_end_s;
    for (std::size_t i = 0; i < in.count; ++i) {
      const auto & s = in.segments[i];
      auto & o = r.trajectory.segments[i];
      o.kind = static_cast<coordinated::PolynomialSegment::Kind>(s.kind);
      o.duration_s = s.duration_s;
      std::copy(s.vx, s.vx + 6, o.velocity_coefficients[0].begin());
      std::copy(s.vy, s.vy + 6, o.velocity_coefficients[1].begin());
      std::copy(s.omega, s.omega + 6, o.velocity_coefficients[2].begin());
      auto & b = r.bounds[i];
      for (std::size_t m = 0; m < 4U; ++m) {
        o.steering_angle[m] = s.steering_angle[m];
        o.steering_rate[m] = s.steering_rate[m];
        o.steering_acceleration[m] = s.steering_acceleration[m];
        std::copy(
          s.steering_coefficients + 6 * m, s.steering_coefficients + 6 * m + 6,
          o.steering_coefficients[m].begin());
        b.modules[m].minimum_angle = s.steering_min_angle[m];
        b.modules[m].maximum_angle = s.steering_max_angle[m];
        std::copy(
          s.steering_derivative_bounds + 3 * m, s.steering_derivative_bounds + 3 * m + 3,
          b.modules[m].steering_derivatives.begin());
        std::copy(
          s.wheel_derivative_bounds + 2 * m, s.wheel_derivative_bounds + 2 * m + 2,
          b.modules[m].wheel_derivatives.begin());
      }
      std::copy(s.planar, s.planar + 3, b.planar.begin());
      std::copy(s.angular, s.angular + 3, b.angular.begin());
      std::copy(s.equivalent, s.equivalent + 3, b.equivalent.begin());
      b.centripetal = s.centripetal;
    }
    return admission->replace(r, {now, now, true, true});
  }
};

struct Drive
{
  Chassis chassis;
  TeleopPlanner * planner;
  std::int64_t origin{0};
  double slowest_ms{0.0};
  int stops{0}, rejections{0};
  bool rejected{false};
  explicit Drive(const Gear & g) : chassis(configuration(g))
  {
    const auto c = configuration(g);
    planner = teleop_create(&c);
  }
  ~Drive() { teleop_destroy(planner); }

  // One 200 ms operator cycle; returns the planner status.
  int cycle(const std::array<double, 3> & target, bool may_reject = false)
  {
    TeleopRequest request{};
    std::int64_t from = chassis.now + 350 * kMs;
    const auto begin = std::chrono::steady_clock::now();
    int status;
    if (chassis.stopped()) {
      status = teleop_start(
        planner, chassis.view.reference.steering_angle.data(), target.data(), kHorizon, &request);
    } else {
      const double at = teleop_handoff(planner, static_cast<double>(from - origin) * 1e-9);
      from = origin + static_cast<std::int64_t>(std::llround(at * 1e9));
      status = teleop_continue(planner, at, target.data(), !rejected, kHorizon, &request);
    }
    slowest_ms = std::max(
      slowest_ms,
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
    if (status == TELEOP_READY) {
      const auto result = chassis.replace(request, from);
      // A plan may leave too little stopping reserve behind the part already committed. The chassis
      // then keeps its plan, which is renewed in the next cycle.
      rejected = may_reject && result.reason == AdmissionReason::stop_reserve;
      if (rejected) {
        ++rejections;
        chassis.run(200);
        return status;
      }
      EXPECT_EQ(result.reason, AdmissionReason::accepted)
        << "reason " << static_cast<int>(result.reason) << " quantity "
        << static_cast<int>(result.quantity) << " value " << result.value << " limit "
        << result.limit;
      chassis.run(2);
      EXPECT_EQ(chassis.view.progress.timeline_revision, chassis.sequence);
      teleop_commit(planner);
      origin = from;
      chassis.run(198);
    } else if (status == TELEOP_NEEDS_STOP) {
      ++stops;
      stop();
    }
    return status;
  }
  void stop()
  {
    EXPECT_EQ(
      chassis.admission
        ->stop(chassis.config.session, chassis.view.progress.epoch, ++chassis.sequence)
        .reason,
      AdmissionReason::stop_accepted);
    int waited = 0;
    do {
      chassis.run(10);
    } while (!chassis.stopped() && ++waited < 500);
    EXPECT_TRUE(chassis.stopped());
  }
};
}  // namespace

class EveryGear : public ::testing::TestWithParam<int>
{
};

TEST_P(EveryGear, HeldStickReachesAndKeepsTheTargetInEveryDirection)
{
  const std::array<double, 3> targets[] = {{0.5, 0, 0},   {-0.5, 0, 0},   {0, 0.4, 0}, {0, -0.4, 0},
                                           {0.3, 0.3, 0}, {-0.2, 0.3, 0}, {0, 0, 0.6}, {0, 0, -0.6},
                                           {0.05, 0, 0},  {0, 0, 0.1}};
  for (const auto & target : targets) {
    Drive drive(kGears[GetParam()]);
    for (int i = 0; i < 80; ++i) {
      ASSERT_EQ(drive.cycle(target), TELEOP_READY) << "cycle " << i;
      ASSERT_FALSE(drive.chassis.stopped()) << "cycle " << i;
    }
    for (std::size_t k = 0; k < 3U; ++k) {
      EXPECT_NEAR(drive.chassis.view.reference.velocity[k], target[k], 1e-3);
    }
    EXPECT_LE(drive.chassis.peak_acceleration, drive.chassis.limits.linear_acceleration + 1e-3);
    drive.stop();
  }
}

TEST_P(EveryGear, MotionEndsByItselfWithoutRenewal)
{
  Drive drive(kGears[GetParam()]);
  for (int i = 0; i < 40; ++i) {
    ASSERT_EQ(drive.cycle({0.5, 0, 0}), TELEOP_READY);
  }
  int waited = 0;
  while (!drive.chassis.stopped() && ++waited < 3000) {
    drive.chassis.run(1);
  }
  EXPECT_LT(waited, 2000);  // remaining window plus controlled braking
  EXPECT_TRUE(drive.chassis.stopped());
}

TEST_P(EveryGear, OrdinaryDrivingRarelyStops)
{
  Drive drive(kGears[GetParam()]);
  int moved = 0;
  for (int i = 0; i < 200; ++i) {
    // Heading and speed drift as in steady manual driving; one reversal every 10 s.
    const double heading = 0.5 * std::sin(0.05 * i) + ((i / 50) % 2 ? 3.14159265 : 0.0);
    const double speed = 0.3 + 0.08 * std::sin(0.1 * i);
    const int status = drive.cycle({speed * std::cos(heading), speed * std::sin(heading), 0}, true);
    ASSERT_NE(status, TELEOP_FAILED) << "cycle " << i;
    moved += status == TELEOP_READY;
  }
  printf(
    "gear %d ordinary: %d moved, %d stops, %d rejected, slowest plan %.1f ms\n", GetParam() + 1,
    moved, drive.stops, drive.rejections, drive.slowest_ms);
  EXPECT_LE(drive.stops, 6);  // three reversals
}

TEST_P(EveryGear, ErraticStickIsAlwaysAdmittedAndNeverFaults)
{
  Drive drive(kGears[GetParam()]);
  int moved = 0;
  for (int i = 0; i < 200; ++i) {
    const double heading = 0.6 * std::sin(0.05 * i) + ((i / 50) % 2 ? 3.14159265 : 0.0);
    const double speed = 0.3 + 0.2 * std::sin(0.31 * i);
    const int status = drive.cycle({speed * std::cos(heading), speed * std::sin(heading), 0}, true);
    ASSERT_NE(status, TELEOP_FAILED) << "cycle " << i;
    moved += status == TELEOP_READY;
  }
  printf(
    "gear %d erratic: %d moved, %d stops, %d rejected, slowest plan %.1f ms\n", GetParam() + 1,
    moved, drive.stops, drive.rejections, drive.slowest_ms);
  EXPECT_GT(moved, 150);
}

INSTANTIATE_TEST_SUITE_P(Profiles, EveryGear, ::testing::Range(0, 4));

TEST(ChassisTeleop, RejectsUnusableConfiguration)
{
  auto c = configuration(kGears[0]);
  c.linear_acceleration = 0.0;
  EXPECT_EQ(teleop_create(&c), nullptr);
  EXPECT_EQ(teleop_create(nullptr), nullptr);
}
