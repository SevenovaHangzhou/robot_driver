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
  static AdmissionResult commit_after_change(ChassisTrajectoryAdmission & admission,
    const ChassisTrajectoryRequest & request)
  {
    admission.epoch_ = request.epoch;
    if (!admission.refresh()) {return {AdmissionReason::geometry};}
    if (coordinated::admit_trajectory_with_bounds(admission.config_.geometry,
      request.trajectory, request.bounds, admission.config_.limits, admission.candidate_) !=
      coordinated::BuildStatus::ready) {return {AdmissionReason::geometry};}
    admission.executor_.step(1, 1, false, true);
    return admission.commit(request);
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
  config.handoff_margin_s = 0.002;
  config.geometry.locations = {{{0.4,0.3},{0.4,-0.3},{-0.4,0.3},{-0.4,-0.3}}};
  for (auto & angle : config.geometry.steering) {angle = {-4.0,4.0,0.0,0.0};}
  auto & l = config.limits;
  l.linear_speed = l.angular_speed = l.linear_acceleration = l.angular_acceleration = 2.0;
  l.equivalent_jerk = l.braking_jerk = 8.0;
  l.linear_deceleration = 2.0; l.centripetal_acceleration = 10.0;
  for (auto & m : l.modules) {m = {2.0,4.0,8.0,3.0,3.0,4.0,8.0};}
  return config;
}
class AdmissionTest : public ::testing::Test
{
protected:
  ChassisAdmissionConfig config{configuration()};
  ChassisTrajectoryExecutor executor{config.limits, config.handoff_margin_s};
  ChassisTrajectoryAdmission admission{executor, config};
  ChassisTrajectoryRequest request{};
  ChassisAdmissionContext context{0,0,true,true};
  coordinated::TransitionPlan plan{};
  void SetUp() override
  {
    ASSERT_EQ(coordinated::plan_from_rest(config.geometry, config.limits, {}, {0.2,0.0,0.0},
      {}, plan), coordinated::TransitionStatus::ready);
    ASSERT_TRUE(coordinated::export_request(config.geometry, config.limits, plan, 2.0,
      request.trajectory));
    request.session = config.session;
    request.epoch = request.sequence = 1U;
    request.limits_version = admission.limits_version();
    request.replace_from_ros_ns = 10'000'000;
    bounds(request);
    executor.step(0,0,true,true);
  }
  void bounds(ChassisTrajectoryRequest & message)
  {
    coordinated::Trajectory admitted{};
    ASSERT_EQ(coordinated::admit_trajectory(config.geometry, message.trajectory, config.limits,
      admitted), coordinated::BuildStatus::ready);
    for (std::size_t i=0; i<admitted.count; ++i) {message.bounds[i]=admitted.segments[i].envelope;}
  }
  void activate()
  {
    ASSERT_EQ(admission.replace(request,context).reason, AdmissionReason::accepted);
    executor.step(1'000'000,1'000'000,true,true);
    executor.step(request.replace_from_ros_ns,request.replace_from_ros_ns,true,true);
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
  EXPECT_EQ(admission.replace(request, context).reason, AdmissionReason::stop_reserve);
  EXPECT_FALSE(executor.step(1, 1, true, true).progress.has_pending);
}

TEST_F(AdmissionTest, RejectsLateLeadVersionAndUnstoppedHolding)
{
  auto message=request;
  message.replace_from_ros_ns=1;
  EXPECT_EQ(admission.replace(message,context).reason,AdmissionReason::late_lead);
  message=request; message.sequence=2; message.limits_version^=1;
  EXPECT_EQ(admission.replace(message,context).reason,AdmissionReason::limits_version);
  message=request; message.sequence=3; context.measured_stopped=false;
  EXPECT_EQ(admission.replace(message,context).reason,AdmissionReason::not_stopped);
}

TEST_F(AdmissionTest, BusyBeforeRtConsumesAndAfterRtStages)
{
  ASSERT_EQ(admission.replace(request,context).reason,AdmissionReason::accepted);
  ++request.sequence;
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::busy);
  executor.step(1'000'000,1'000'000,true,true);
  ++request.sequence;
  context.ros_now_ns=context.steady_now_ns=1'000'000;
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::busy);
  EXPECT_EQ(executor.step(10'000'000,10'000'000,true,true).progress.active_sequence,1U);
}

TEST_F(AdmissionTest, RejectsBoundsWithSegmentQuantityValueAndLimit)
{
  request.bounds[0].modules[2].steering_derivatives[0]=9.0;
  const auto rejected=admission.replace(request,context);
  EXPECT_EQ(rejected.reason,AdmissionReason::limit);
  EXPECT_EQ(rejected.segment,0U);
  EXPECT_EQ(rejected.quantity,AdmissionQuantity::steering_rate);
  EXPECT_EQ(rejected.value,9.0);
  EXPECT_EQ(rejected.limit,2.0);
  EXPECT_FALSE(executor.step(1,1,true,true).progress.has_pending);
}

TEST_F(AdmissionTest, IntegerRosPhaseAcceptsAcceleratingReplacementAndPromotesSavedPending)
{
  constexpr std::int64_t base=1'800'000'000'000'000'000;
  request.replace_from_ros_ns=base+10'000'000;
  context={base,0,true,true};
  ASSERT_EQ(admission.replace(request,context).reason,AdmissionReason::accepted);
  executor.step(base+1'000'000,1'000'000,true,true);
  executor.step(request.replace_from_ros_ns,10'000'000,true,true);
  const double phase=0.05;
  coordinated::TransitionPlan next{};
  ASSERT_EQ(coordinated::plan_from_plan(config.geometry,config.limits,plan,phase,{0.25,0.0,0.0},
    {},next),coordinated::TransitionStatus::ready);
  ChassisTrajectoryRequest replacement=request;
  replacement.sequence=2; replacement.base_active_sequence=1;
  replacement.replace_from_ros_ns=request.replace_from_ros_ns+50'000'000;
  ASSERT_TRUE(coordinated::export_request(config.geometry,config.limits,next,2.0,replacement.trajectory));
  bounds(replacement);
  context={request.replace_from_ros_ns+20'000'000,30'000'000,true,false};
  executor.step(context.ros_now_ns,context.steady_now_ns,true,true);
  auto discontinuous = replacement;
  discontinuous.trajectory.segments[0].steering_rate[0] += 1e-5;
  const auto rejected = admission.replace(discontinuous,context);
  EXPECT_EQ(rejected.reason,AdmissionReason::continuity);
  EXPECT_EQ(rejected.quantity,AdmissionQuantity::steering_rate);
  EXPECT_NEAR(rejected.value,1e-5,1e-15);
  EXPECT_EQ(rejected.limit,1e-6);
  replacement.sequence=3;
  ASSERT_EQ(admission.replace(replacement,context).reason,AdmissionReason::accepted);
  executor.step(context.ros_now_ns+1'000'000,31'000'000,true,true);
  const auto & switched=executor.step(replacement.replace_from_ros_ns,60'000'000,true,true);
  EXPECT_EQ(switched.progress.active_sequence,3U);
  EXPECT_EQ(switched.progress.state,ChassisTrajectoryState::track);
}

TEST_F(AdmissionTest, RejectsLateHandoff)
{
  activate();
  request.sequence=2; request.base_active_sequence=1;
  request.replace_from_ros_ns+=static_cast<std::int64_t>(request.trajectory.track_end_s*1e9);
  context={10'000'000,10'000'000,true,false};
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::late_handoff);
}

TEST_F(AdmissionTest, CommitFenceRejectsChangedEpochWithoutPublishing)
{
  // Entry checks and candidate calculation were already tested by replace. Exercise
  // the actual commit boundary with a real executor transition, not mocked atomics.
  EXPECT_EQ(ChassisAdmissionTestPeer::commit_after_change(admission,request).reason,
    AdmissionReason::not_ready);
  EXPECT_FALSE(executor.step(2,2,true,true).progress.has_pending);
}

TEST_F(AdmissionTest, StopIgnoresClockAndCandidatePayloadThenAcceptsNewEpoch)
{
  ASSERT_EQ(admission.replace(request,context).reason,AdmissionReason::accepted);
  EXPECT_EQ(admission.stop(config.session,1,2).reason,AdmissionReason::stop_accepted);
  const auto & held=executor.step(1'000'000,1'000'000,true,false);
  ASSERT_EQ(held.progress.epoch,2U);
  EXPECT_FALSE(held.progress.has_pending);
  request.epoch=2; request.sequence=1;
  context={1'000'000,1'000'000,true,true};
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::accepted);
}

TEST_F(AdmissionTest, StaleStateAndIdentityFailuresDoNotPublish)
{
  auto message=request; message.session[0]=2;
  EXPECT_EQ(admission.replace(message,context).reason,AdmissionReason::session);
  message=request; message.epoch=2;
  EXPECT_EQ(admission.replace(message,context).reason,AdmissionReason::epoch);
  context.steady_now_ns=config.max_state_age_ns+1;
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::not_ready);
  EXPECT_EQ(admission.replace(request,context).reason,AdmissionReason::sequence);
}

TEST(ChassisAdmission, FiftyPlanCorpusAndOptionalAdmissionTiming)
{
  const auto config = configuration();
  std::mt19937 random(0x5070U);
  const std::array<coordinated::BodyVector,5> directions{{
    {1.,0.,0.}, {0.,1.,0.}, {0.7,0.7,0.}, {0.,0.,1.}, {1.,0.2,0.3}}};
  double total_us=0., maximum_us=0.;
  std::size_t samples=0;
  for (const auto & direction : directions) {
    for (unsigned int trial=0; trial<5; ++trial) {
      auto target=direction;
      const double scale=0.15+static_cast<double>(random()%1000U)/10000.;
      for (auto & value : target) {value*=scale;}
      coordinated::TransitionPlan plan{};
      ASSERT_EQ(coordinated::plan_from_rest(config.geometry,config.limits,{},target,{},plan),
        coordinated::TransitionStatus::ready);
      auto executor=std::make_unique<ChassisTrajectoryExecutor>(config.limits,config.handoff_margin_s);
      auto admission=std::make_unique<ChassisTrajectoryAdmission>(*executor,config);
      ChassisTrajectoryRequest message{};
      message.session=config.session; message.epoch=message.sequence=1;
      message.limits_version=admission->limits_version(); message.replace_from_ros_ns=10'000'000;
      const auto prepare = [&](const coordinated::TransitionPlan & current) {
        ASSERT_TRUE(coordinated::export_request(config.geometry,config.limits,current,1.,message.trajectory));
        coordinated::Trajectory full{};
        ASSERT_EQ(coordinated::admit_trajectory(config.geometry,message.trajectory,config.limits,full),
          coordinated::BuildStatus::ready);
        for (std::size_t i=0; i<full.count; ++i) {message.bounds[i]=full.segments[i].envelope;}
      };
      prepare(plan);
      executor->step(0,0,true,true);
      const auto measure = [&](const ChassisAdmissionContext & context) {
        const auto start=std::chrono::steady_clock::now();
        const auto accepted=admission->replace(message,context);
        const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        ASSERT_EQ(accepted.reason,AdmissionReason::accepted);
        total_us+=us; maximum_us=std::max(maximum_us,us); ++samples;
      };
      measure({0,0,true,true});
      executor->step(1'000'000,1'000'000,true,true);
      executor->step(10'000'000,10'000'000,true,true);
      // Use the exact ROS integer phase for the planner too, including rounding to ns.
      const auto offset=static_cast<std::int64_t>(std::ceil(plan.time_to_target_s*1e9))+10'000'000;
      const double phase=static_cast<double>(offset)*1e-9;
      for (auto & value : target) {value*=1.2;}
      coordinated::TransitionPlan replacement{};
      ASSERT_EQ(coordinated::plan_from_plan(config.geometry,config.limits,plan,phase,target,{},replacement),
        coordinated::TransitionStatus::ready);
      prepare(replacement);
      message.sequence=2; message.base_active_sequence=1;
      message.replace_from_ros_ns=10'000'000+offset;
      const auto now=message.replace_from_ros_ns-config.handoff_lead_ns;
      executor->step(now,now,true,true);
      measure({now,now,true,false});
    }
  }
  EXPECT_EQ(samples,50U);
  if (std::getenv("SWERVE_ADMISSION_TIMING")) {
    std::cout << "synchronous admission: samples=" << samples << " mean_us=" << total_us/50.
      << " max_us=" << maximum_us << '\n';
  }
}

TEST(ChassisLimitsVersion, StableAndChangesWhenGeometryOrAnyLimitChanges)
{
  const auto config=configuration();
  const auto version=chassis_limits_version(config.geometry,config.limits);
  EXPECT_EQ(version,chassis_limits_version(config.geometry,config.limits));
  auto geometry=config.geometry;
  geometry.steering[1].margin_rad=0.01;
  EXPECT_NE(version,chassis_limits_version(geometry,config.limits));
  auto limits=config.limits;
  limits.modules[3].steering_braking_jerk+=1;
  EXPECT_NE(version,chassis_limits_version(config.geometry,limits));
  limits=config.limits; limits.centripetal_acceleration+=1;
  EXPECT_NE(version,chassis_limits_version(config.geometry,limits));
}
}  // namespace
}  // namespace ctrl_swerve
