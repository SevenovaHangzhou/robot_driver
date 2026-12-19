#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <new>
#include <thread>
#include <tuple>
#include <vector>

#include "ctrl_rolling_trajectory/rolling_execution.hpp"
#include "rolling_buffer_fixture.hpp"

namespace
{
thread_local bool track_execution_allocations = false;
thread_local std::uint64_t execution_allocations = 0U;

// Keep GCC's allocator-pair optimization from diagnosing this deliberate test replacement
// as a mismatched standard new/delete. Both replacements use the same malloc/free pair.
[[gnu::noinline]] void releaseExecutionTestMemory(void * memory) noexcept
{
  std::free(memory);
}
}  // namespace

void * operator new(std::size_t size)
{
  if (track_execution_allocations) {
    ++execution_allocations;
  }
  if (void * memory = std::malloc(size == 0U ? 1U : size)) {
    return memory;
  }
  throw std::bad_alloc();
}

void * operator new[](std::size_t size)
{
  return ::operator new(size);
}
void operator delete(void * memory) noexcept
{
  releaseExecutionTestMemory(memory);
}
void operator delete[](void * memory) noexcept
{
  releaseExecutionTestMemory(memory);
}
void operator delete(void * memory, std::size_t) noexcept
{
  releaseExecutionTestMemory(memory);
}
void operator delete[](void * memory, std::size_t) noexcept
{
  releaseExecutionTestMemory(memory);
}

namespace ctrl_rolling_trajectory::test
{
namespace
{

constexpr std::int64_t kStartRos = 10'000'000'000;
constexpr std::uint64_t kArrival = 5'000'000'000U;

class RollingExecutionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    configuration.nominal_period_ns = kMs;
    configuration.maximum_period_ns = 2U * kMs;
    configuration.replace_lead_ns = 10U * kMs;
    configuration.update_timeout_ns = 5'000U * kMs;
    configuration.low_water_guard_ns = 2U * kMs;
    configuration.stop_envelope.deceleration.fill(4.0);
    configuration.stop_envelope.jerk.fill(100.0);
    configuration.stop_envelope.lift.back() = true;
    buffer_configuration.capacity = 64U;
    buffer_configuration.max_horizon_ns = 5'000U * kMs;
    buffer_configuration.splice_position_tolerance.fill(1.0e-9);
    buffer_configuration.splice_velocity_tolerance.fill(1.0e-9);
    for (auto & axis : envelope.axes) {
      axis = AxisEnvelope{-10.0, 10.0, 2.0, 2.0, 4.0, 4.0, 4.0, 4.0, 0.0, 0.0};
    }
    ASSERT_TRUE(buffer.configure(buffer_configuration, envelope));
    ASSERT_TRUE(buffer.reset(JointPoint{}));
  }

  void activate()
  {
    ASSERT_TRUE(execution.configure(configuration, envelope));
    const std::array<double, kAxisCount> zeros{};
    ASSERT_TRUE(execution.activate(JointPoint{}, zeros, zeros));
    execution.publishState(kArrival);
  }

  void start()
  {
    ASSERT_TRUE(execution.startSession(
      execution.view().session_epoch + 1U, execution.latestPublicationSequence() + 1U, kStartRos));
  }

  void admit(const std::vector<JointPoint> & points, bool final, std::uint64_t arrival = kArrival)
  {
    const auto input = views(points);
    AdmissionContext context;
    ASSERT_TRUE(execution.readAdmissionContext(arrival, context));
    TrajectoryImage candidate;
    ASSERT_EQ(
      buffer.prepare(
        {points.front().time_ns, input.data(), input.size(), final}, context, candidate),
      RejectCode::kNone);
    ASSERT_TRUE(execution.readAdmissionContext(arrival, context));
    ASSERT_EQ(buffer.commit(candidate, context), RejectCode::kNone);
    ASSERT_TRUE(
      execution.publishTrajectory(execution.view().session_epoch, buffer.image(), arrival));
  }

  void running(bool final = false)
  {
    activate();
    start();
    admit({point(0U), point(1'000U, 0.1, final ? 0.0 : 0.2)}, final);
    ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
    execution.publishState(kArrival);
    ASSERT_EQ(execution.view().session_state, SessionState::kRunning);
  }

  void advance(std::size_t cycles)
  {
    for (std::size_t cycle = 0U; cycle < cycles; ++cycle) {
      steady += kMs;
      ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs)));
      execution.publishState(steady);
    }
  }

  void expectSample(std::uint64_t time_ns)
  {
    JointPoint expected;
    ASSERT_TRUE(sampleTrajectoryImage(buffer.image(), time_ns, expected));
    EXPECT_EQ(execution.desired().time_ns, expected.time_ns);
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      EXPECT_DOUBLE_EQ(execution.desired().positions[axis], expected.positions[axis]);
      EXPECT_DOUBLE_EQ(execution.desired().velocities[axis], expected.velocities[axis]);
    }
  }

  RollingExecution execution;
  RollingExecutionConfiguration configuration;
  DynamicEnvelope envelope;
  RollingBuffer buffer;
  BufferConfiguration buffer_configuration;
  std::uint64_t steady{kArrival};
};

// Synthetic 15-axis trace. Only axis 0 accelerates at 6 rad/s² unless specified.
class GuardedStopTest : public RollingExecutionTest
{
protected:
  void SetUp() override
  {
    RollingExecutionTest::SetUp();
    configuration.replace_lead_ns = 4U * kMs;
    configuration.update_timeout_ns = 200U * kMs;
    buffer_configuration.max_horizon_ns = 600U * kMs;
    for (std::size_t i = 0; i < kAxisCount; ++i) {
      const bool lift = i == kAxisCount - 1;
      const double limit = lift         ? 0.4
                           : i % 7 < 3  ? 6.511125307490046
                           : i % 7 == 3 ? 8.698895524864938
                                        : 15.62680545773123;
      envelope.axes[i] = {-1., 1., 1., 1., limit, limit, limit, limit, 0., 0.};
      configuration.stop_envelope.deceleration[i] = lift ? 0.8 : limit;
      configuration.stop_envelope.jerk[i] = lift ? 20.0 : 250.0;
    }
    ASSERT_TRUE(buffer.configure(buffer_configuration, envelope));
    ASSERT_TRUE(buffer.reset(JointPoint{}));
  }

  JointPoint end(double sign = 1.) const
  {
    auto last = point(160U);
    last.positions[0] = sign * .0768;
    last.velocities[0] = sign * .96;
    return last;
  }

  void checkCycle(int elapsed_ms, int lead_ms)
  {
    const auto stamp = kArrival + static_cast<std::uint64_t>(elapsed_ms + lead_ms) * kMs;
    ASSERT_TRUE(execution.tick(kStartRos + elapsed_ms * 1'000'000LL, stamp, kMs))
      << "elapsed ms " << elapsed_ms;
    execution.publishState(stamp);
    const auto & q = execution.desired();
    for (std::size_t i = 0; i < kAxisCount; ++i) {
      const auto & axis = envelope.axes[i];
      ASSERT_TRUE(std::isfinite(q.accelerations[i]));
      ASSERT_GE(q.positions[i], axis.position_lower + axis.position_margin_lower);
      ASSERT_LE(q.positions[i], axis.position_upper - axis.position_margin_upper);
      ASSERT_GE(q.velocities[i], -axis.velocity_negative);
      ASSERT_LE(q.velocities[i], axis.velocity_positive);
    }
  }
};

TEST_F(GuardedStopTest, LossOfInputNeverEntersAnInfeasibleBrake)
{
  activate();
  start();
  admit({point(0U), end()}, false);
  bool braking = false;
  double peak = 0.;
  for (int t = -10; t <= 500; ++t) {
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, 10));
    peak = std::max(peak, execution.desired().velocities[0]);
    if (execution.state() == SessionState::kStopping) {
      if (!braking) {
        EXPECT_EQ(t, 155);
        EXPECT_NEAR(execution.desired().velocities[0], .924, 1e-12);
      }
      braking = true;
    }
    if (braking) {
      EXPECT_EQ(execution.stopReason(), StopReason::kVelocityGuard);
    }
  }
  EXPECT_TRUE(braking);
  EXPECT_NEAR(peak, .996, 1e-12);
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.desired().velocities, JointPoint{}.velocities);
  EXPECT_EQ(execution.desired().accelerations, JointPoint{}.accelerations);
}

TEST_F(GuardedStopTest, ScheduledStartExpiredBeforeMotionStaysAtRest)
{
  activate();
  start();
  admit({point(0U), end()}, false);
  for (int t = -300; t <= 100; ++t) {
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, 300));
    ASSERT_EQ(execution.desired().positions, JointPoint{}.positions) << t;
    ASSERT_EQ(execution.desired().velocities, JointPoint{}.velocities) << t;
  }
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.stopReason(), StopReason::kUpdateTimeout);
}

class ScheduledStartTest : public GuardedStopTest,
                           public ::testing::WithParamInterface<std::tuple<int, bool, bool>>
{
};

TEST_P(ScheduledStartTest, OnlyFreshOrFinalWindowsCanStartMoving)
{
  const auto [lead, renew, final] = GetParam();
  activate();
  start();
  auto last = end();
  if (final) {
    last.positions[0] = .0256;  // Same initial acceleration, rest-to-rest.
    last.velocities[0] = 0.0;
  }
  admit({point(0U), last}, final);
  const bool expired = !final && !renew && lead >= 200;
  int first_motion = -1;
  for (int t = -lead; t <= 500; ++t) {
    if (renew && t == -10) {
      admit({point(0U), last}, final, kArrival + static_cast<std::uint64_t>(lead - 10) * kMs);
    }
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, lead));
    const auto & q = execution.desired();
    if (first_motion < 0 && q.positions[0] != 0.0) first_motion = t;
    if (t <= 0 || expired) {
      ASSERT_EQ(q.positions, JointPoint{}.positions) << t;
      ASSERT_EQ(q.velocities, JointPoint{}.velocities) << t;
      ASSERT_EQ(q.accelerations, JointPoint{}.accelerations) << t;
    }
    if (t <= 0) {
      ASSERT_EQ(execution.state(), t < 0 ? SessionState::kPriming : SessionState::kRunning);
      ASSERT_EQ(execution.stopReason(), StopReason::kNone);
    } else if (expired) {
      ASSERT_EQ(execution.state(), SessionState::kHolding);
      ASSERT_EQ(execution.stopReason(), StopReason::kUpdateTimeout);
    } else if (final) {
      ASSERT_EQ(execution.state(), t < 160 ? SessionState::kRunning : SessionState::kHolding);
      ASSERT_EQ(execution.stopReason(), t < 160 ? StopReason::kNone : StopReason::kCompleted);
    } else {
      // 199 + 1 == 200 is still valid. A new prestart batch resets the arrival clock.
      const int brake_at = renew ? 155 : 2;
      if (t < brake_at) {
        ASSERT_EQ(execution.state(), SessionState::kRunning);
        ASSERT_EQ(execution.stopReason(), StopReason::kNone);
      } else {
        ASSERT_TRUE(
          execution.state() == SessionState::kStopping ||
          execution.state() == SessionState::kHolding);
        ASSERT_EQ(
          execution.stopReason(), renew ? StopReason::kVelocityGuard : StopReason::kUpdateTimeout);
        if (!renew && t == 2) {
          EXPECT_NEAR(q.positions[0], .000003, 1e-14);
          EXPECT_NEAR(q.velocities[0], .006, 1e-14);
          EXPECT_NEAR(q.accelerations[0], 6., 1e-12);
        }
      }
    }
  }
  EXPECT_EQ(first_motion, expired ? -1 : 1);
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.desired().velocities, JointPoint{}.velocities);
  if (final) {
    EXPECT_EQ(execution.desired().positions, last.positions);
  }
}

INSTANTIATE_TEST_SUITE_P(
  Reservation, ScheduledStartTest,
  ::testing::Combine(::testing::Values(199, 200, 201, 300), ::testing::Bool(), ::testing::Bool()));

TEST_F(GuardedStopTest, ReversePeakIsGuardedWithSynchronizedArmsAndIndependentLift)
{
  activate();
  start();
  auto last = end(-1.);
  last.positions[7] = .0128;
  last.velocities[7] = .16;
  last.positions.back() = .00128;
  last.velocities.back() = .016;
  admit({point(0U), last}, false);
  double minimum = 0.;
  bool lift_held_during_arm_brake = false;
  for (int t = -10; t <= 500; ++t) {
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, 10));
    const auto & q = execution.desired();
    minimum = std::min(minimum, q.velocities[0]);
    if (t >= 155) {
      ASSERT_EQ(execution.stopReason(), StopReason::kVelocityGuard);
    }
    if (
      execution.state() == SessionState::kStopping && q.velocities.back() == 0.0 &&
      q.velocities[0] < -.1 && q.velocities[7] > .01) {
      lift_held_during_arm_brake = true;
    }
  }
  EXPECT_TRUE(lift_held_during_arm_brake);
  EXPECT_NEAR(minimum, -.996, 1e-12);
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.desired().velocities, JointPoint{}.velocities);
}

TEST_F(GuardedStopTest, FeasibleStopKeepsTheOriginalLowWaterReason)
{
  activate();
  start();
  auto last = end();
  last.positions[0] *= .5;
  last.velocities[0] *= .5;
  admit({point(0U), last}, false);
  for (int t = -10; t <= 500; ++t) {
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, 10));
    ASSERT_EQ(execution.stopReason(), t < 159 ? StopReason::kNone : StopReason::kLowWater);
  }
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.desired().velocities, JointPoint{}.velocities);
}

TEST_F(GuardedStopTest, StretchedBrakeChecksInteriorExtremaBetweenSamples)
{
  for (double sign : {-1., 1.}) {
    auto limits = envelope;
    auto candidate = point(0);
    candidate.velocities[1] = .7;  // Stretches the shorter arm stop.
    candidate.velocities[0] = sign * .2;
    candidate.accelerations[0] = sign * 1.125;  // Peak after 4.5 ms.
    const double exact_peak = .2 + 1.125 * 1.125 / 500.;
    (sign > 0 ? limits.axes[0].velocity_positive : limits.axes[0].velocity_negative) =
      exact_peak - .00001;
    StopTrajectory stop;
    ASSERT_TRUE(stop.configure(limits, configuration.stop_envelope));
    EXPECT_EQ(stop.check(candidate), StopReason::kVelocityGuard);
    EXPECT_FALSE(stop.begin(candidate));
    EXPECT_EQ(stop.state(), StopTrajectoryState::kIdle);

    // The initial velocity opposes the acceleration. The terminal position
    // is legal but velocity reverses after ~4.4 ms, outside the position margin.
    candidate.velocities[0] = -sign * .02;
    candidate.accelerations[0] = sign * 5.;
    candidate.positions[0] = -sign * .99997;
    ASSERT_EQ(stop.check(candidate), StopReason::kPositionGuard);
    EXPECT_FALSE(stop.begin(candidate));
    candidate.positions[0] = -sign * .9999;
    ASSERT_EQ(stop.check(candidate), StopReason::kNone);
    ASSERT_TRUE(stop.begin(candidate));
  }
}

TEST_F(GuardedStopTest, SubcycleNonFinalInputExpiresWithoutSamplingPastItsEnd)
{
  activate();
  start();
  JointPoint tiny;
  tiny.time_ns = kMs / 2;
  tiny.positions[0] = .00000075;
  tiny.velocities[0] = .003;
  admit({point(0U), tiny}, false);
  ASSERT_NO_FATAL_FAILURE(checkCycle(0, 10));
  ASSERT_NO_FATAL_FAILURE(checkCycle(1, 10));
  EXPECT_EQ(execution.state(), SessionState::kHolding);
  EXPECT_EQ(execution.stopReason(), StopReason::kLowWater);
  EXPECT_EQ(execution.desired().positions, JointPoint{}.positions);
}

TEST_F(GuardedStopTest, ZeroVelocityDuringMotionIsNotAStationaryStart)
{
  activate();
  start();
  auto middle = point(50U);
  middle.positions[0] = .001;
  admit({point(0U), middle, point(100U)}, false);
  for (int t = -10; t <= 50; ++t) {
    ASSERT_NO_FATAL_FAILURE(checkCycle(t, 10));
  }
  const auto prior = execution.desired();
  ASSERT_EQ(prior.velocities[0], 0.0);
  ASSERT_LT(prior.accelerations[0], 0.0);
  ASSERT_TRUE(execution.tick(kStartRos + 51'000'000, kArrival + 201U * kMs, kMs));
  EXPECT_EQ(execution.stopReason(), StopReason::kUpdateTimeout);
  EXPECT_EQ(execution.state(), SessionState::kStopping);
  EXPECT_EQ(execution.desired().accelerations, prior.accelerations);
  ASSERT_TRUE(execution.tick(kStartRos + 52'000'000, kArrival + 202U * kMs, kMs));
  EXPECT_LT(execution.desired().positions[0], prior.positions[0]);
}

TEST_F(GuardedStopTest, GuardAndBrakeDoNotAllocate)
{
  activate();
  start();
  admit({point(0U), end()}, false);
  execution_allocations = 0U;
  track_execution_allocations = true;
  bool good = true;
  for (int t = 0; t <= 500; ++t) {
    const auto stamp = kArrival + static_cast<std::uint64_t>(t + 10) * kMs;
    good &= execution.tick(kStartRos + t * 1'000'000LL, stamp, kMs);
    execution.publishState(stamp);
  }
  track_execution_allocations = false;
  EXPECT_TRUE(good);
  EXPECT_EQ(execution_allocations, 0U);
  EXPECT_EQ(execution.stopReason(), StopReason::kVelocityGuard);
  EXPECT_EQ(execution.state(), SessionState::kHolding);
}

TEST_F(RollingExecutionTest, RequiresUsableExplicitConfiguration)
{
  auto invalid = configuration;
  invalid.nominal_period_ns = 0U;
  EXPECT_FALSE(execution.configure(invalid, envelope));
  invalid = configuration;
  invalid.update_timeout_ns = configuration.maximum_period_ns - 1U;
  EXPECT_FALSE(execution.configure(invalid, envelope));
  invalid = configuration;
  invalid.low_water_guard_ns = 0U;
  EXPECT_FALSE(execution.configure(invalid, envelope));
  activate();
  EXPECT_FALSE(execution.configure(configuration, envelope));
}

TEST_F(RollingExecutionTest, TakeoverPreservesSourceCommandAndRejectsWithoutPartialChanges)
{
  ASSERT_TRUE(execution.configure(configuration, envelope));
  JointPoint hold = point(0U, 0.25);
  std::array<double, kAxisCount> actual{};
  std::array<double, kAxisCount> tolerance{};
  actual.fill(0.375);
  tolerance.fill(0.125);
  actual.back() = std::nextafter(0.375, 1.0);
  EXPECT_FALSE(execution.activate(hold, actual, tolerance));
  EXPECT_EQ(execution.desired().positions, JointPoint{}.positions);
  actual.back() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(execution.activate(hold, actual, tolerance));
  actual.back() = 0.375;
  ASSERT_TRUE(execution.activate(hold, actual, tolerance));
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.desired().positions, hold.positions);
}

TEST_F(RollingExecutionTest, SessionHandoffRequiresAnIdleExecutionOwner)
{
  running();
  const auto previous = execution.view();
  EXPECT_FALSE(execution.startSession(previous.session_epoch + 1U, 2U, kStartRos));
  EXPECT_EQ(execution.view().active_generation, previous.active_generation);
  EXPECT_EQ(execution.view().session_epoch, previous.session_epoch);
  execution.deactivate();
  EXPECT_FALSE(execution.startSession(previous.session_epoch + 1U, 2U, kStartRos));
  EXPECT_FALSE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
}

TEST_F(RollingExecutionTest, FutureStartUsesLatestPrestartBatchAndHoldsExactCommand)
{
  activate();
  start();
  admit({point(0U), point(500U, 0.025, 0.1)}, false);
  admit({point(500U, 0.025, 0.1), point(1'000U, 0.1, 0.2)}, false);
  ASSERT_TRUE(execution.tick(kStartRos - 1, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kPriming);
  EXPECT_EQ(execution.desired().positions, JointPoint{}.positions);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().active_generation, 2U);
  EXPECT_EQ(execution.view().buffered_until_ns, 1'000U * kMs);
  expectSample(0U);
}

TEST_F(RollingExecutionTest, FinalUsesExactCubicAndClampsAnOffGridEndpointWithoutUpdates)
{
  activate();
  start();
  auto terminal = point(1'000U, 0.1);
  terminal.time_ns += 371'123U;
  admit({point(0U), terminal}, true);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, 700'000));
  std::uint64_t elapsed = 0U;
  while (execution.view().session_state == SessionState::kRunning) {
    elapsed = std::min(elapsed + 700'000U, terminal.time_ns);
    ASSERT_TRUE(execution.tick(kStartRos - 1, kArrival + 10'000U * kMs, 700'000));
    expectSample(elapsed);
  }
  EXPECT_EQ(execution.view().execution_time_ns, terminal.time_ns);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kCompleted);
  EXPECT_EQ(execution.desired().positions, terminal.positions);
  EXPECT_EQ(execution.desired().velocities, terminal.velocities);
  EXPECT_TRUE(execution.tick(kStartRos, kArrival, -1));
  EXPECT_EQ(execution.desired().positions, terminal.positions);
}

TEST_F(RollingExecutionTest, ValidActualPeriodAdvancesIndependentlyOfRosTime)
{
  running();
  ASSERT_TRUE(execution.tick(kStartRos - 1'000'000'000, kArrival + kMs, 1'234'567));
  expectSample(1'234'567U);
}

TEST_F(RollingExecutionTest, OffGridReplacementPreservesTheOldPrefix)
{
  running();
  advance(100U);
  const auto previous = buffer.image();
  JointPoint splice;
  ASSERT_TRUE(sampleTrajectoryImage(previous, 300'123'456U, splice));
  admit({splice, point(1'200U, 0.15)}, true, steady);
  ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs)));
  JointPoint old_sample;
  ASSERT_TRUE(sampleTrajectoryImage(previous, 101U * kMs, old_sample));
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    // Splitting one cubic recomputes its coefficients; only floating-point roundoff may differ.
    EXPECT_NEAR(execution.desired().positions[axis], old_sample.positions[axis], 1.0e-15);
    EXPECT_NEAR(execution.desired().velocities[axis], old_sample.velocities[axis], 1.0e-15);
  }
  EXPECT_EQ(execution.view().active_generation, 2U);
  advance(300U);
  expectSample(401U * kMs);
}

TEST_F(RollingExecutionTest, NonFinalReplacementOfFinalRestoresUpdateTimeout)
{
  configuration.update_timeout_ns = 20U * kMs;
  running(true);
  advance(50U);
  JointPoint splice;
  ASSERT_TRUE(sampleTrajectoryImage(buffer.image(), 100U * kMs, splice));
  admit({splice, point(1'000U, 0.15, 0.2)}, false, steady);
  ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs)));
  ASSERT_TRUE(execution.tick(kStartRos, steady + 20U * kMs + 1U, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kStopping);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kUpdateTimeout);
}

TEST_F(RollingExecutionTest, TimeoutEqualityPassesThenBrakesFromDesiredWithoutAJump)
{
  configuration.update_timeout_ns = 200U * kMs;
  running();
  advance(100U);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival + 200U * kMs, static_cast<std::int64_t>(kMs)));
  const auto braking_start = execution.desired();
  ASSERT_TRUE(
    execution.tick(kStartRos, kArrival + 200U * kMs + 1U, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.desired().positions, braking_start.positions);
  EXPECT_EQ(execution.desired().velocities, braking_start.velocities);
  EXPECT_EQ(execution.view().session_state, SessionState::kStopping);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kUpdateTimeout);
  EXPECT_EQ(execution.desired().accelerations, braking_start.accelerations);
  advance(100U);
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
  EXPECT_GT(execution.desired().positions[0], braking_start.positions[0]);
  EXPECT_LE(execution.desired().positions[0], envelope.axes[0].position_upper);
  EXPECT_DOUBLE_EQ(execution.desired().accelerations[0], 0.0);
  EXPECT_DOUBLE_EQ(execution.desired().velocities[0], 0.0);
}

TEST_F(RollingExecutionTest, BackwardSteadyClockTriggersTimeout)
{
  running();
  advance(100U);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival - 1U, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().stop_reason, StopReason::kUpdateTimeout);
}

TEST_F(RollingExecutionTest, ClockAnomalyBrakesUsingNominalPeriodEvenWhenLaterPeriodIsValid)
{
  running();
  advance(100U);
  const auto previous = execution.desired();
  ASSERT_TRUE(execution.tick(kStartRos, steady, 0));
  EXPECT_EQ(execution.view().stop_reason, StopReason::kClockAnomaly);
  EXPECT_EQ(execution.desired().positions, previous.positions);
  ASSERT_TRUE(execution.tick(kStartRos, steady, 1'750'000));
  constexpr double dt = 0.001;
  const double jerk = configuration.stop_envelope.jerk[0];
  EXPECT_NEAR(
    execution.desired().velocities[0],
    previous.velocities[0] + previous.accelerations[0] * dt - 0.5 * jerk * dt * dt, 1.0e-15);
  EXPECT_NEAR(execution.desired().accelerations[0], previous.accelerations[0] - jerk * dt, 1.0e-15);
  EXPECT_EQ(execution.view().execution_time_ns, 101U * kMs);
}

TEST_F(RollingExecutionTest, PeriodAboveMaximumAndNegativePeriodAreInvalid)
{
  running(true);
  advance(100U);
  ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(2U * kMs + 1U)));
  EXPECT_EQ(execution.view().stop_reason, StopReason::kClockAnomaly);
  const auto time_before = execution.view().execution_time_ns;
  ASSERT_TRUE(execution.tick(kStartRos, steady, -1));
  EXPECT_EQ(execution.view().execution_time_ns, time_before + kMs);
}

TEST_F(RollingExecutionTest, NoInitialHorizonRequirementAndNonFinalStopsBelowLowWaterGuard)
{
  activate();
  start();
  admit({point(0U), point(4U)}, false);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kRunning);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kRunning);  // Equality is allowed.
  EXPECT_EQ(execution.view().execution_time_ns, 2U * kMs);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kLowWater);
}

TEST_F(RollingExecutionTest, AdmittedStreamStopsLocallyBeforeThePositionLimit)
{
  envelope.axes[0].position_upper = 0.095;
  ASSERT_TRUE(buffer.configure(buffer_configuration, envelope));
  ASSERT_TRUE(buffer.reset(JointPoint{}));
  activate();
  start();
  admit({point(0U), point(100U, 0.01, 0.2), point(500U, 0.09, 0.2)}, false);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  for (std::size_t cycle = 0;
       cycle < 1500U && execution.view().session_state != SessionState::kHolding; ++cycle) {
    advance(1U);
    EXPECT_LE(execution.desired().positions[0], envelope.axes[0].position_upper);
  }
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kPositionGuard);
  EXPECT_DOUBLE_EQ(execution.desired().velocities[0], 0.0);
  EXPECT_DOUBLE_EQ(execution.desired().accelerations[0], 0.0);
}

TEST_F(RollingExecutionTest, FinalAtRestDoesNotUseTheNonFinalWatermark)
{
  activate();
  start();
  admit({point(0U), point(4U)}, true);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)));
  advance(4U);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kCompleted);
  EXPECT_EQ(execution.view().execution_time_ns, 4U * kMs);
}

TEST_F(RollingExecutionTest, StopReasonLatchesAndNewSourceCannotInterruptBraking)
{
  running();
  advance(100U);
  ASSERT_TRUE(
    execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs), StopReason::kLowWater));
  auto unconsumed = buffer.image();
  unconsumed.generation += 1U;
  ASSERT_TRUE(execution.publishTrajectory(execution.view().session_epoch, unconsumed, steady));
  ASSERT_TRUE(execution.tick(
    kStartRos, steady, static_cast<std::int64_t>(kMs), StopReason::kInternalInvariant));
  EXPECT_EQ(execution.view().active_generation, 1U);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kLowWater);
  advance(100U);
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
  auto anchor = execution.desired();
  anchor.time_ns = 0U;
  ASSERT_TRUE(buffer.reset(anchor));
  start();
  const auto held = execution.desired();
  auto finish = held;
  finish.time_ns = 1'000U * kMs;
  finish.positions.fill(held.positions[0] + 0.05);
  admit({held, finish}, true, steady);
  ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().session_state, SessionState::kRunning);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kNone);
}

TEST_F(RollingExecutionTest, PublishedStateRemainsCoherentWhileLiveAdmissionFenceAdvances)
{
  running();
  const auto completed = execution.readPublishedState();
  ASSERT_TRUE(execution.tick(kStartRos, kArrival + kMs, static_cast<std::int64_t>(kMs)));
  AdmissionContext context;
  ASSERT_TRUE(execution.readAdmissionContext(kArrival + kMs, context));
  EXPECT_EQ(execution.readPublishedState().execution_time_ns, completed.execution_time_ns);
  EXPECT_EQ(context.execution_time_ns, kMs);
  EXPECT_EQ(context.replaceable_from_ns, configuration.replace_lead_ns + kMs);
  execution.publishState(kArrival + kMs);
  EXPECT_EQ(execution.readPublishedState().execution_time_ns, kMs);
}

TEST_F(RollingExecutionTest, ConsumedGenerationIsVisibleBeforeCompletedPublication)
{
  running();
  JointPoint splice;
  ASSERT_TRUE(sampleTrajectoryImage(buffer.image(), 100U * kMs, splice));
  admit({splice, point(1'200U, 0.15)}, true);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival + kMs, static_cast<std::int64_t>(kMs)));
  AdmissionContext context;
  ASSERT_TRUE(execution.readAdmissionContext(kArrival + kMs, context));
  EXPECT_EQ(execution.readPublishedState().active_generation, 1U);
  EXPECT_EQ(context.active_generation, 2U);
  EXPECT_EQ(context.execution_time_ns, kMs);
}

TEST_F(RollingExecutionTest, CommitRejectsPreparedReplacementAfterLiveFenceMoves)
{
  running();
  AdmissionContext before;
  ASSERT_TRUE(execution.readAdmissionContext(kArrival, before));
  JointPoint splice;
  ASSERT_TRUE(sampleTrajectoryImage(buffer.image(), before.replaceable_from_ns, splice));
  const std::vector<JointPoint> points{splice, point(1'200U, 0.15)};
  const auto input = views(points);
  TrajectoryImage candidate;
  ASSERT_EQ(
    buffer.prepare({splice.time_ns, input.data(), input.size(), true}, before, candidate),
    RejectCode::kNone);
  ASSERT_TRUE(execution.tick(kStartRos, kArrival + kMs, static_cast<std::int64_t>(kMs)));
  AdmissionContext latest;
  ASSERT_TRUE(execution.readAdmissionContext(kArrival + kMs, latest));
  EXPECT_EQ(buffer.commit(candidate, latest), RejectCode::kLateReplace);
  EXPECT_EQ(buffer.image().generation, 1U);
}

TEST_F(RollingExecutionTest, AdmissionRejectsStalePublicationUntilExecutionPublishesAgain)
{
  running();
  AdmissionContext context;
  EXPECT_TRUE(execution.readAdmissionContext(kArrival + configuration.maximum_period_ns, context));
  EXPECT_FALSE(
    execution.readAdmissionContext(kArrival + configuration.maximum_period_ns + 1U, context));
  EXPECT_FALSE(execution.readAdmissionContext(kArrival - 1U, context));
  execution.publishState(kArrival + 3U * kMs);
  EXPECT_TRUE(execution.readAdmissionContext(kArrival + 3U * kMs, context));
}

TEST_F(RollingExecutionTest, AdmissionUsesExecutionFenceWithoutOldBrakingHorizon)
{
  for (auto & axis : envelope.axes) {
    axis.stop_acceleration_positive = 2.0;
    axis.stop_acceleration_negative = 2.0;
  }
  ASSERT_TRUE(buffer.configure(buffer_configuration, envelope));
  ASSERT_TRUE(buffer.reset(JointPoint{}));
  running();
  ASSERT_TRUE(execution.tick(kStartRos, kArrival + kMs, static_cast<std::int64_t>(kMs)));
  AdmissionContext context;
  ASSERT_TRUE(execution.readAdmissionContext(kArrival + kMs, context));
}

TEST_F(RollingExecutionTest, InvalidNewSnapshotCannotContinueUsingTheReleasedReadingSlot)
{
  running();
  advance(100U);
  const auto prior = execution.desired();
  auto wrong = buffer.image();
  ++wrong.generation;
  ASSERT_TRUE(execution.publishTrajectory(execution.view().session_epoch - 1U, wrong, steady));
  ASSERT_TRUE(execution.tick(kStartRos, steady, static_cast<std::int64_t>(kMs)));
  EXPECT_EQ(execution.view().stop_reason, StopReason::kInternalInvariant);
  EXPECT_EQ(execution.desired().positions, prior.positions);
  for (std::size_t count = 0U; count < 20U; ++count) {
    wrong.points[0U].positions.fill(9.0);
    ASSERT_TRUE(execution.publishTrajectory(execution.view().session_epoch, wrong, steady));
  }
  advance(100U);
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
  EXPECT_LT(execution.desired().positions[0U], 0.1);
}

TEST_F(RollingExecutionTest, DeactivatePreservesCommandAndReactivationRejectsOldCompletedState)
{
  running(true);
  advance(1'000U);
  const auto held = execution.desired();
  const auto old_epoch = execution.readPublishedState().session_epoch;
  execution.deactivate();
  EXPECT_EQ(execution.desired().positions, held.positions);
  const std::array<double, kAxisCount> tolerance{};
  ASSERT_TRUE(execution.activate(held, held.positions, tolerance));
  EXPECT_GT(execution.view().session_epoch, old_epoch);
  EXPECT_EQ(execution.view().stop_reason, StopReason::kNone);
  EXPECT_EQ(execution.view().active_generation, 0U);
  start();
  EXPECT_EQ(execution.view().execution_time_ns, 0U);
}

TEST_F(RollingExecutionTest, ConcurrentCompletedPublicationsNeverMixPositionAndTime)
{
  running(true);
  std::atomic_bool complete{false};
  std::atomic_bool coherent{true};
  std::atomic<std::size_t> reads{0U};
  const auto image = buffer.image();
  std::thread reader([&]() {
    while (!complete.load(std::memory_order_acquire)) {
      const auto state = execution.readPublishedState();
      JointPoint expected;
      if (
        !sampleTrajectoryImage(image, state.execution_time_ns, expected) ||
        expected.positions != state.desired.positions ||
        expected.velocities != state.desired.velocities) {
        coherent.store(false, std::memory_order_release);
      }
      reads.fetch_add(1U, std::memory_order_relaxed);
    }
  });
  while (reads.load(std::memory_order_acquire) == 0U) {
    std::this_thread::yield();
  }
  bool succeeded = true;
  for (std::size_t cycle = 0U; cycle < 1'000U; ++cycle) {
    succeeded = execution.tick(kStartRos, kArrival + cycle * kMs, static_cast<std::int64_t>(kMs)) &&
                succeeded;
    execution.publishState(kArrival + cycle * kMs);
  }
  complete.store(true, std::memory_order_release);
  reader.join();
  EXPECT_TRUE(succeeded);
  EXPECT_TRUE(coherent.load(std::memory_order_acquire));
}

TEST_F(RollingExecutionTest, RunningAndStoppingPathsDoNotAllocate)
{
  running(true);
  execution_allocations = 0U;
  track_execution_allocations = true;
  bool succeeded = true;
  for (std::size_t cycle = 0U; cycle < 100U; ++cycle) {
    succeeded = execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)) && succeeded;
    execution.publishState(kArrival);
  }
  succeeded = execution.tick(kStartRos, kArrival, 0) && succeeded;
  for (std::size_t cycle = 0U; cycle < 100U; ++cycle) {
    succeeded = execution.tick(kStartRos, kArrival, static_cast<std::int64_t>(kMs)) && succeeded;
    execution.publishState(kArrival);
  }
  track_execution_allocations = false;
  EXPECT_TRUE(succeeded);
  EXPECT_EQ(execution_allocations, 0U);
  EXPECT_EQ(execution.view().session_state, SessionState::kHolding);
}

}  // namespace
}  // namespace ctrl_rolling_trajectory::test
