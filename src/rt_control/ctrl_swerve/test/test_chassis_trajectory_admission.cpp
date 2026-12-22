#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <random>
#include <memory>

#include "ctrl_swerve/chassis_trajectory_admission.hpp"
#include "ctrl_swerve/twist_governor.hpp"

namespace ctrl_swerve
{
class ChassisAdmissionTestPeer
{
public:
  static AdmissionResult commit_after_change(
    ChassisTrajectoryAdmission & admission, const ChassisTrajectoryRequest & request)
  {
    admission.epoch_ = request.epoch;
    const auto snapshot = admission.executor_.state();
    if (!admission.reconcile_install(snapshot)) {
      return {AdmissionReason::geometry};
    }
    if (
      coordinated::admit_trajectory_with_bounds(
        admission.config_.geometry, request.trajectory, request.bounds, admission.config_.limits,
        admission.candidate_) != coordinated::BuildStatus::ready) {
      return {AdmissionReason::geometry};
    }
    admission.executor_.step(1, false);
    return admission.commit(request, snapshot.progress, true);
  }
};
namespace
{
ChassisAdmissionConfig configuration()
{
  ChassisAdmissionConfig config{};
  config.session[0] = 1U;
  config.handoff_lead_ns = 2'000'000;
  config.max_state_age_ns = 200'000'000;
  config.clock_jump_tolerance_ns = 200'000'000;
  config.handoff_margin_s = 0.002;
  config.geometry.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : config.geometry.steering) {
    angle = {-4.0, 4.0, 0.0, 0.0};
  }
  auto & l = config.limits;
  l.linear_speed = l.angular_speed = l.linear_acceleration = l.angular_acceleration = 2.0;
  l.equivalent_jerk = l.braking_jerk = 8.0;
  l.linear_deceleration = 2.0;
  l.centripetal_acceleration = 10.0;
  for (auto & m : l.modules) {
    m = {2.0, 4.0, 8.0, 3.0, 3.0, 4.0, 8.0};
  }
  return config;
}
class AdmissionTest : public ::testing::Test
{
protected:
  ChassisAdmissionConfig config{configuration()};
  ChassisTrajectoryExecutor executor{config.limits, config.handoff_margin_s};
  ChassisTrajectoryAdmission admission{executor, config};
  ChassisTrajectoryRequest request{};
  ChassisAdmissionContext context{0, 0, true, true};
  coordinated::TransitionPlan plan{};
  void SetUp() override
  {
    ASSERT_EQ(
      coordinated::plan_from_rest(config.geometry, config.limits, {}, {0.2, 0.0, 0.0}, {}, plan),
      coordinated::TransitionStatus::ready);
    ASSERT_TRUE(
      coordinated::export_request(config.geometry, config.limits, plan, 2.0, request.trajectory));
    request.session = config.session;
    request.epoch = request.sequence = 1U;
    request.limits_version = admission.limits_version();
    request.replace_from_ros_ns = 10'000'000;
    bounds(request);
    executor.step(0, true);
  }
  void bounds(ChassisTrajectoryRequest & message)
  {
    coordinated::Trajectory admitted{};
    ASSERT_EQ(
      coordinated::admit_trajectory(config.geometry, message.trajectory, config.limits, admitted),
      coordinated::BuildStatus::ready);
    for (std::size_t i = 0; i < admitted.count; ++i) {
      message.bounds[i] = admitted.segments[i].envelope;
    }
  }
  AdmissionResult replace(const ChassisTrajectoryRequest & message)
  {
    // The fixture advances RT synchronously, so the view is stable for this call.
    return admission.replace(message, context, executor.state());
  }
  void activate()
  {
    ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
    executor.step(1'000'000, true);
    executor.step(request.replace_from_ros_ns, true);
  }
};

TEST_F(AdmissionTest, ZeroLengthTrackCannotPublishAnUnstoppableLaunch)
{
  request.trajectory = {};
  request.trajectory.count = 1;
  auto & segment = request.trajectory.segments[0];
  segment.duration_s = 1.;
  segment.velocity_coefficients[0][1] = .1;
  bounds(request);
  EXPECT_EQ(replace(request).reason, AdmissionReason::stop_reserve);
  EXPECT_FALSE(executor.step(1, true).progress.has_pending);
}

TEST_F(AdmissionTest, RejectsLateLeadVersionAndUnstoppedHolding)
{
  auto message = request;
  message.replace_from_ros_ns = 1;
  EXPECT_EQ(replace(message).reason, AdmissionReason::late_lead);
  message = request;
  message.sequence = 2;
  message.limits_version ^= 1;
  EXPECT_EQ(replace(message).reason, AdmissionReason::limits_version);
  message = request;
  message.sequence = 3;
  context.measured_stopped = false;
  EXPECT_EQ(replace(message).reason, AdmissionReason::not_stopped);
}

TEST_F(AdmissionTest, OnlyUnconfirmedEditsAreBusyAndSameTimeReplaces)
{
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  ++request.sequence;
  EXPECT_EQ(replace(request).reason, AdmissionReason::busy);
  executor.step(1'000'000, true);
  ++request.sequence;
  context.ros_now_ns = context.steady_now_ns = 1'000'000;
  EXPECT_EQ(replace(request).reason, AdmissionReason::base_changed);
  request.base_revision = 1;
  ++request.sequence;
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  const auto installed = executor.step(2'000'000, true);
  EXPECT_EQ(installed.progress.timeline_revision, 4U);
  EXPECT_EQ(installed.pending_sequence, 4U);
  EXPECT_EQ(executor.step(10'000'000, true).progress.active_sequence, 4U);
}

TEST_F(AdmissionTest, RollingBeforeLaunchPreservesThePrefixAndSupersedesLaterCommands)
{
  constexpr std::int64_t ms = 1'000'000;
  request.trajectory = {};
  request.trajectory.count = 1;
  request.trajectory.track_end_s = 1.;
  auto & ramp = request.trajectory.segments[0];
  ramp.duration_s = 2.;
  ramp.velocity_coefficients[0][2] = .4;
  const auto publish = [&](int now, int at, double v, double a, double quadratic) {
    ramp.velocity_coefficients[0] = {v, 2 * a, quadratic};
    bounds(request);
    request.replace_from_ros_ns = at * ms;
    context = {now * ms, now * ms, true, true};
    const auto accepted = replace(request);
    EXPECT_EQ(accepted.reason, AdmissionReason::accepted);
    const auto & view = executor.step((now + 1) * ms, true);
    EXPECT_EQ(view.progress.timeline_revision, request.sequence);
    request.base_revision = request.sequence++;
  };
  publish(0, 100, 0., 0., .4);
  publish(20, 280, .00324, .036, .2);
  publish(40, 500, .01358, .058, 0.);
  ASSERT_EQ(executor.step(100 * ms, true).progress.active_sequence, 1U);
  publish(100, 380, .00734, .046, 0.);
  for (int tick = 102; tick <= 550; ++tick) {
    const auto & view = executor.step(tick * ms, true);
    const double x = (tick - 100) * .001, y = (tick - 280) * .001, z = (tick - 380) * .001;
    const double expected = tick < 280   ? .1 * x * x
                            : tick < 380 ? .00324 + .036 * y + .05 * y * y
                                         : .00734 + .046 * z;
    ASSERT_EQ(view.progress.timeline_revision, 4U) << tick;
    ASSERT_EQ(view.progress.active_sequence, tick < 280 ? 1U : tick < 380 ? 2U : 4U);
    EXPECT_NEAR(view.reference.velocity[0], expected, 1e-12);
    EXPECT_NEAR(executor.phase().position_s, tick < 280 ? x : tick < 380 ? y : z, 1e-12);
    EXPECT_EQ(view.pending_sequence, tick < 280 ? 2U : tick < 380 ? 4U : 0U);
  }
}

TEST_F(AdmissionTest, TwentyHertzBeforeAndAfterLaunchWithBoundedStorage)
{
  constexpr std::int64_t ms = 1'000'000;
  request.trajectory = {};
  request.trajectory.count = 1;
  request.trajectory.segments[0].duration_s = 2.;
  request.trajectory.track_end_s = 1.;
  bounds(request);
  for (int tick = 0; tick <= 2500; ++tick) {
    if (tick % 50 == 0) {
      context = {tick * ms, tick * ms, true, true};
      request.sequence = static_cast<std::uint64_t>(tick / 50 + 1);
      request.base_revision = request.sequence - 1;
      request.replace_from_ros_ns = (tick + 450) * ms;
      ASSERT_EQ(replace(request).reason, AdmissionReason::accepted) << tick;
    }
    const auto & v = executor.step(tick * ms, true);
    ASSERT_EQ(v.progress.timeline_revision, request.sequence);
    ASSERT_EQ(
      v.progress.active_sequence, tick < 450 ? 0U : static_cast<unsigned>((tick - 450) / 50 + 1));
  }
}

TEST_F(AdmissionTest, CapacityRejectDoesNotDisplaceAnInstalledPrefix)
{
  request.trajectory = {};
  request.trajectory.count = 1;
  request.trajectory.segments[0].duration_s = 2.;
  request.trajectory.track_end_s = 1.;
  bounds(request);
  for (std::uint64_t i = 1; i <= coordinated::kImageSegments; ++i) {
    request.sequence = i;
    request.base_revision = i - 1;
    request.replace_from_ros_ns += 10'000'000;
    ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
    context.ros_now_ns = ++context.steady_now_ns;
    ASSERT_EQ(executor.step(context.steady_now_ns, true).progress.timeline_revision, i);
  }
  request.base_revision = request.sequence++;
  request.replace_from_ros_ns += 10'000'000;
  EXPECT_EQ(replace(request).reason, AdmissionReason::capacity);
  const auto & v = executor.step(20'000'000, true);
  EXPECT_EQ(v.progress.active_sequence, 1U);
  EXPECT_EQ(v.pending_sequence, 2U);
  EXPECT_EQ(v.progress.timeline_revision, coordinated::kImageSegments);
}

TEST_F(AdmissionTest, StopOnHandoffInvalidatesInstalledAndUnconfirmedSuffixes)
{
  request.trajectory = {};
  request.trajectory.count = 1;
  request.trajectory.segments[0].duration_s = 2.;
  request.trajectory.track_end_s = 1.;
  bounds(request);
  for (unsigned i = 1; i <= 3; ++i) {
    request.sequence = i;
    request.base_revision = i - 1;
    request.replace_from_ros_ns = i * 10'000'000;
    ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
    if (i < 3) {
      context.ros_now_ns = context.steady_now_ns = i * 5'000'000;
      executor.step(context.steady_now_ns, true);
    }
  }
  ASSERT_EQ(admission.stop(config.session, 1, 4).reason, AdmissionReason::stop_accepted);
  const auto & state = executor.step(20'000'000, true);
  EXPECT_EQ(state.progress.epoch, 2U);
  EXPECT_EQ(state.progress.timeline_revision, 0U);
  EXPECT_EQ(state.pending_sequence, 0U);
  EXPECT_EQ(state.candidate_rejection, ChassisTrajectoryReason::stale_epoch);
  EXPECT_EQ(executor.step(40'000'000, true).progress.active_sequence, 0U);
}

TEST_F(AdmissionTest, RejectsHorizonOverflowAndRecoversFromMissedInstallation)
{
  request.replace_from_ros_ns = 750'000'001;
  EXPECT_EQ(replace(request).reason, AdmissionReason::horizon);
  ++request.sequence;
  request.replace_from_ros_ns = 750'000'000;
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  const auto & late = executor.step(750'000'000, true);
  EXPECT_EQ(late.candidate_rejection, ChassisTrajectoryReason::late);
  EXPECT_EQ(late.progress.timeline_revision, 0U);
  context = {750'000'000, 750'000'000, true, true};
  ++request.sequence;
  request.replace_from_ros_ns += 10'000'000;
  EXPECT_EQ(replace(request).reason, AdmissionReason::accepted);
  EXPECT_EQ(executor.step(751'000'000, true).progress.timeline_revision, 3U);
}

TEST_F(AdmissionTest, LateEditKeepsInstalledPlanAndItsRevisionForRetry)
{
  request.trajectory = {};
  request.trajectory.count = 1;
  request.trajectory.segments[0].duration_s = 2.;
  request.trajectory.track_end_s = 1.;
  bounds(request);
  activate();
  context = {10'000'000, 10'000'000, true, false};
  request.base_revision = 1;
  request.sequence = 2;
  request.replace_from_ros_ns = 30'000'000;
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  const auto & late = executor.step(30'000'000, true);
  EXPECT_EQ(late.candidate_rejection, ChassisTrajectoryReason::late);
  EXPECT_EQ(late.progress.timeline_revision, 1U);
  EXPECT_EQ(late.progress.active_sequence, 1U);
  context = {30'000'000, 30'000'000, true, false};
  request.sequence = 3;
  request.replace_from_ros_ns = 50'000'000;
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  EXPECT_EQ(executor.step(31'000'000, true).progress.timeline_revision, 3U);
}

TEST_F(AdmissionTest, RejectsBoundsWithSegmentQuantityValueAndLimit)
{
  request.bounds[0].modules[2].steering_derivatives[0] = 9.0;
  const auto rejected = replace(request);
  EXPECT_EQ(rejected.reason, AdmissionReason::limit);
  EXPECT_EQ(rejected.segment, 0U);
  EXPECT_EQ(rejected.quantity, AdmissionQuantity::steering_rate);
  EXPECT_EQ(rejected.value, 9.0);
  EXPECT_EQ(rejected.limit, 2.0);
  EXPECT_FALSE(executor.step(1, true).progress.has_pending);
}

TEST_F(AdmissionTest, IntegerRosPhaseAcceptsAcceleratingReplacementAndPromotesSavedPending)
{
  constexpr std::int64_t base = 1'800'000'000'000'000'000;
  request.replace_from_ros_ns = base + 10'000'000;
  context = {base, 0, true, true};
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  executor.step(1'000'000, true);
  executor.step(10'000'000, true);
  const double phase = 0.05;
  coordinated::TransitionPlan next{};
  ASSERT_EQ(
    coordinated::plan_from_plan(
      config.geometry, config.limits, plan, phase, {0.25, 0.0, 0.0}, {}, next),
    coordinated::TransitionStatus::ready);
  ChassisTrajectoryRequest replacement = request;
  replacement.sequence = 2;
  replacement.base_revision = 1;
  replacement.replace_from_ros_ns = request.replace_from_ros_ns + 50'000'000;
  ASSERT_TRUE(
    coordinated::export_request(config.geometry, config.limits, next, 2.0, replacement.trajectory));
  bounds(replacement);
  context = {request.replace_from_ros_ns + 20'000'000, 30'000'000, true, false};
  executor.step(context.steady_now_ns, true);
  auto discontinuous = replacement;
  discontinuous.trajectory.segments[0].steering_rate[0] += 1e-5;
  const auto rejected = replace(discontinuous);
  EXPECT_EQ(rejected.reason, AdmissionReason::continuity);
  EXPECT_EQ(rejected.quantity, AdmissionQuantity::steering_rate);
  EXPECT_NEAR(rejected.value, 1e-5, 1e-15);
  EXPECT_EQ(rejected.limit, 1e-6);
  replacement.sequence = 3;
  ASSERT_EQ(replace(replacement).reason, AdmissionReason::accepted);
  executor.step(31'000'000, true);
  const auto & switched = executor.step(60'000'000, true);
  EXPECT_EQ(switched.progress.active_sequence, 3U);
  EXPECT_EQ(switched.progress.state, ChassisTrajectoryState::track);
}

TEST_F(AdmissionTest, RejectedFirstReplaceDoesNotFixTheClockAnchor)
{
  auto rejected = request;
  rejected.replace_from_ros_ns = 1;
  EXPECT_EQ(replace(rejected).reason, AdmissionReason::late_lead);
  request.sequence = 2;
  request.replace_from_ros_ns = 100'000'000;
  context = {50'000'000, 80'000'000, true, true};
  EXPECT_EQ(replace(request).reason, AdmissionReason::accepted);
}

TEST_F(AdmissionTest, RejectsNewEditWhenRosAndSteadyLeadsDisagree)
{
  activate();
  request.sequence = 2;
  request.base_revision = 1;
  request.replace_from_ros_ns += static_cast<std::int64_t>(request.trajectory.track_end_s * 1e9);
  context = {request.replace_from_ros_ns - 20'000'000, 10'000'000, true, false};
  EXPECT_EQ(replace(request).reason, AdmissionReason::clock_jump);
}

TEST_F(AdmissionTest, CommitFenceRejectsChangedEpochWithoutPublishing)
{
  // Entry checks and candidate calculation were already tested by replace. Exercise
  // the actual commit boundary with a real executor transition, not mocked atomics.
  EXPECT_EQ(
    ChassisAdmissionTestPeer::commit_after_change(admission, request).reason,
    AdmissionReason::not_ready);
  EXPECT_FALSE(executor.step(2, true).progress.has_pending);
}

TEST_F(AdmissionTest, StopIgnoresClockAndCandidatePayloadThenAcceptsNewEpoch)
{
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  EXPECT_EQ(admission.stop(config.session, 1, 2).reason, AdmissionReason::stop_accepted);
  const auto & held = executor.step(1'000'000, true);
  ASSERT_EQ(held.progress.epoch, 2U);
  EXPECT_FALSE(held.progress.has_pending);
  request.epoch = 2;
  request.sequence = 1;
  context = {1'000'000, 1'000'000, true, true};
  EXPECT_EQ(replace(request).reason, AdmissionReason::accepted);
}

TEST_F(AdmissionTest, StaleStateAndIdentityFailuresDoNotPublish)
{
  auto message = request;
  message.session[0] = 2;
  EXPECT_EQ(replace(message).reason, AdmissionReason::session);
  message = request;
  message.epoch = 2;
  EXPECT_EQ(replace(message).reason, AdmissionReason::epoch);
  context.steady_now_ns = config.max_state_age_ns + 1;
  EXPECT_EQ(replace(request).reason, AdmissionReason::not_ready);
  EXPECT_EQ(replace(request).reason, AdmissionReason::sequence);
}

TEST_F(AdmissionTest, UsesCapturedStateButRejectsAFutureOrExpiredCapture)
{
  const auto captured = executor.state();
  executor.step(56'397, true);
  EXPECT_EQ(replace(request).reason, AdmissionReason::not_ready);
  ++request.sequence;
  context.steady_now_ns = config.max_state_age_ns + 1;
  EXPECT_EQ(admission.replace(request, context, captured).reason, AdmissionReason::not_ready);
  ++request.sequence;
  context.steady_now_ns = 0;
  ASSERT_EQ(admission.replace(request, context, captured).reason, AdmissionReason::accepted);
  EXPECT_EQ(executor.step(1'000'000, true).progress.timeline_revision, request.sequence);
}

TEST_F(AdmissionTest, RevisionChangeAfterCaptureCannotOverwriteInstalledEdit)
{
  const auto before = executor.state();
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  ASSERT_EQ(executor.step(1'000'000, true).progress.timeline_revision, 1U);
  ++request.sequence;
  context.ros_now_ns = context.steady_now_ns = 1'000'000;
  EXPECT_EQ(admission.replace(request, context, before).reason, AdmissionReason::busy);
  EXPECT_EQ(executor.step(2'000'000, true).progress.timeline_revision, 1U);
  request.base_revision = 1;
  ++request.sequence;
  context.ros_now_ns = context.steady_now_ns = 2'000'000;
  ASSERT_EQ(replace(request).reason, AdmissionReason::accepted);
  EXPECT_EQ(executor.step(3'000'000, true).progress.timeline_revision, request.sequence);
}

TEST(ChassisAdmission, FiftyPlanCorpusAndOptionalAdmissionTiming)
{
  const auto config = configuration();
  std::mt19937 random(0x5070U);
  const std::array<coordinated::BodyVector, 5> directions{
    {{1., 0., 0.}, {0., 1., 0.}, {0.7, 0.7, 0.}, {0., 0., 1.}, {1., 0.2, 0.3}}};
  double total_us = 0., maximum_us = 0.;
  std::size_t samples = 0;
  for (const auto & direction : directions) {
    for (unsigned int trial = 0; trial < 5; ++trial) {
      auto target = direction;
      const double scale = 0.15 + static_cast<double>(random() % 1000U) / 10000.;
      for (auto & value : target) {
        value *= scale;
      }
      coordinated::TransitionPlan plan{};
      ASSERT_EQ(
        coordinated::plan_from_rest(config.geometry, config.limits, {}, target, {}, plan),
        coordinated::TransitionStatus::ready);
      auto executor =
        std::make_unique<ChassisTrajectoryExecutor>(config.limits, config.handoff_margin_s);
      auto admission = std::make_unique<ChassisTrajectoryAdmission>(*executor, config);
      ChassisTrajectoryRequest message{};
      message.session = config.session;
      message.epoch = message.sequence = 1;
      message.limits_version = admission->limits_version();
      message.replace_from_ros_ns = 10'000'000;
      const auto prepare = [&](const coordinated::TransitionPlan & current) {
        ASSERT_TRUE(coordinated::export_request(
          config.geometry, config.limits, current, 1., message.trajectory));
        coordinated::Trajectory full{};
        ASSERT_EQ(
          coordinated::admit_trajectory(config.geometry, message.trajectory, config.limits, full),
          coordinated::BuildStatus::ready);
        for (std::size_t i = 0; i < full.count; ++i) {
          message.bounds[i] = full.segments[i].envelope;
        }
      };
      prepare(plan);
      executor->step(0, true);
      const auto measure = [&](const ChassisAdmissionContext & context) {
        const auto start = std::chrono::steady_clock::now();
        const auto accepted = admission->replace(message, context, executor->state());
        const double us =
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
            .count();
        ASSERT_EQ(accepted.reason, AdmissionReason::accepted);
        total_us += us;
        maximum_us = std::max(maximum_us, us);
        ++samples;
      };
      measure({0, 0, true, true});
      executor->step(1'000'000, true);
      executor->step(10'000'000, true);
      // Use the exact ROS integer phase for the planner too, including rounding to ns.
      const auto offset =
        static_cast<std::int64_t>(std::ceil(plan.time_to_target_s * 1e9)) + 10'000'000;
      const double phase = static_cast<double>(offset) * 1e-9;
      for (auto & value : target) {
        value *= 1.2;
      }
      coordinated::TransitionPlan replacement{};
      ASSERT_EQ(
        coordinated::plan_from_plan(
          config.geometry, config.limits, plan, phase, target, {}, replacement),
        coordinated::TransitionStatus::ready);
      prepare(replacement);
      message.sequence = 2;
      message.base_revision = 1;
      message.replace_from_ros_ns = 10'000'000 + offset;
      const auto now = message.replace_from_ros_ns - config.handoff_lead_ns;
      executor->step(now, true);
      measure({now, now, true, false});
    }
  }
  EXPECT_EQ(samples, 50U);
  if (std::getenv("SWERVE_ADMISSION_TIMING")) {
    std::cout << "synchronous admission: samples=" << samples << " mean_us=" << total_us / 50.
              << " max_us=" << maximum_us << '\n';
  }
}

TEST(ChassisLimitsVersion, StableAndChangesWhenGeometryOrAnyLimitChanges)
{
  const auto config = configuration();
  const auto version = chassis_limits_version(config.geometry, config.limits);
  EXPECT_EQ(version, chassis_limits_version(config.geometry, config.limits));
  auto geometry = config.geometry;
  geometry.steering[1].margin_rad = 0.01;
  EXPECT_NE(version, chassis_limits_version(geometry, config.limits));
  auto limits = config.limits;
  limits.modules[3].steering_braking_jerk += 1;
  EXPECT_NE(version, chassis_limits_version(config.geometry, limits));
  limits = config.limits;
  limits.centripetal_acceleration += 1;
  EXPECT_NE(version, chassis_limits_version(config.geometry, limits));
}
}  // namespace
}  // namespace ctrl_swerve
