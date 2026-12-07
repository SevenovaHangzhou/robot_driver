#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "ctrl_swerve/trajectory_executor.hpp"

namespace ctrl_swerve::coordinated
{
namespace
{
Geometry model()
{
  Geometry result;
  result.locations = {{{0.4, 0.3}, {0.4, -0.3}, {-0.4, 0.3}, {-0.4, -0.3}}};
  for (auto & angle : result.steering) { angle = {-2.0, 2.0, 0.0, 0.0}; }
  return result;
}
Limits caps()
{
  Limits value;
  value.linear_speed = value.angular_speed = 1.0;
  value.linear_acceleration = value.angular_acceleration = 2.0;
  value.equivalent_jerk = 10.0;
  value.linear_deceleration = 2.0;
  value.braking_jerk = 10.0;
  value.centripetal_acceleration = 10.0;
  for (auto & module : value.modules) { module = {2.0, 4.0, 10.0, 2.0, 4.0, 4.0, 10.0}; }
  return value;
}
TrajectoryCommand command(std::uint64_t epoch, std::uint64_t sequence = 1)
{
  TrajectoryCommand value;
  value.epoch = epoch;
  value.sequence = sequence;
  value.start_ns = 2000000000LL;
  value.deadline_ns = 5000000000LL;
  value.request.count = 2;
  value.request.track_end_s = 3.0;
  auto & ramp = value.request.segments[0];
  ramp.duration_s = 2.0;
  ramp.velocity_coefficients[0] = {0.0, 0.0, 0.0, 1.0, -1.5, 0.6};
  auto & reserve = value.request.segments[1];
  reserve.duration_s = 4.0;
  reserve.velocity_coefficients[0][0] = 0.1;
  return value;
}
ExecutorState wait_result(TrajectoryExecutor & executor, std::int64_t now = 1000000000LL)
{
  ExecutorState result;
  for (int i = 0; i < 500; ++i) {
    result = executor.step(now, true, true);
    if (executor.inflight_sequence() == 0) { return result; }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ADD_FAILURE() << "Admission did not complete";
  return result;
}
TEST(TrajectoryExecutor, PublishesOnlyAtScheduledStartAndKeepsTransmittedTime)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  ASSERT_TRUE(executor.submit(command(executor.epoch())));
  const auto staged = wait_result(executor);
  ASSERT_EQ(staged.result, CommandResult::staged);
  EXPECT_DOUBLE_EQ(staged.reference.wheel_speed[0], 0.0);
  const auto & active = executor.step(3000000000LL, true, true);
  ASSERT_EQ(active.phase, ExecutionPhase::track);
  EXPECT_EQ(active.active_sequence, 1U);
  EXPECT_NEAR(active.reference.velocity[0], 0.05, 1e-12);
  EXPECT_NEAR(active.reference.wheel_speed[0], 0.05, 1e-12);
}
TEST(TrajectoryExecutor, StopCancelsInFlightAndOldEpochCannotResume)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  const auto old_epoch = executor.epoch();
  ASSERT_TRUE(executor.submit(command(old_epoch)));
  executor.request_stop(old_epoch, 2);
  executor.step(1000000000LL, true, true);
  const auto stopped = wait_result(executor);
  EXPECT_NE(executor.epoch(), old_epoch);
  EXPECT_EQ(stopped.phase, ExecutionPhase::holding);
  EXPECT_EQ(stopped.staged_sequence, 0U);
  EXPECT_FALSE(executor.submit(command(old_epoch, 3)));
  EXPECT_DOUBLE_EQ(executor.step(3000000000LL, true, true).reference.velocity[0], 0.0);
}
TEST(TrajectoryExecutor, ExpiryStopsOnCommonPathAndNeverRenewsFromDuplicate)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  const auto sent = command(executor.epoch());
  ASSERT_TRUE(executor.submit(sent));
  ASSERT_EQ(wait_result(executor).result, CommandResult::staged);
  executor.step(2000000000LL, true, true);
  executor.step(4000000000LL, true, true);
  const auto braking = executor.step(4995000000LL, true, true);
  EXPECT_EQ(braking.phase, ExecutionPhase::stopping);
  EXPECT_NEAR(braking.reference.velocity[0], 0.1, 1e-12);
  EXPECT_FALSE(executor.submit(sent));
  const auto & stopped = executor.step(7000000000LL, true, true);
  EXPECT_EQ(stopped.phase, ExecutionPhase::holding);
  EXPECT_DOUBLE_EQ(stopped.reference.wheel_speed[0], 0.0);
}
TEST(TrajectoryExecutor, LateAndDiscontinuousCandidatesCannotReplaceHold)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  ASSERT_TRUE(executor.submit(command(executor.epoch())));
  EXPECT_EQ(wait_result(executor, 3000000000LL).reason, RejectReason::late);
  auto discontinuous = command(executor.epoch(), 2);
  discontinuous.start_ns = 4000000000LL;
  discontinuous.deadline_ns = 7000000000LL;
  discontinuous.request.segments[0].velocity_coefficients[0] = {0.1, 0, 0, 0, 0, 0};
  ASSERT_TRUE(executor.submit(discontinuous));
  EXPECT_EQ(wait_result(executor, 3000000000LL).reason, RejectReason::continuity);
  EXPECT_DOUBLE_EQ(executor.step(5000000000LL, true, true).reference.wheel_speed[0], 0.0);
}
TEST(TrajectoryExecutor, FaultAndClockJumpInvalidatePreparedHandoff)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  ASSERT_TRUE(executor.submit(command(executor.epoch())));
  ASSERT_EQ(wait_result(executor).result, CommandResult::staged);
  EXPECT_EQ(executor.step(1100000000LL, true, false).staged_sequence, 0U);
  EXPECT_EQ(executor.step(1200000000LL, false, false).phase, ExecutionPhase::fault);
  EXPECT_EQ(executor.step(3000000000LL, true, true).phase, ExecutionPhase::fault);
}
TEST(TrajectoryExecutor, ActivatingPreparedPlanDoesNotAcknowledgeRejectedPlan)
{
  TrajectoryExecutor executor(model(), caps(), 0.01);
  executor.activate({});
  ASSERT_TRUE(executor.submit(command(executor.epoch())));
  ASSERT_EQ(wait_result(executor).result, CommandResult::staged);
  ASSERT_TRUE(executor.submit(command(executor.epoch(), 2)));
  ASSERT_EQ(wait_result(executor).reason, RejectReason::busy);
  const auto & active = executor.step(3000000000LL, true, true);
  EXPECT_EQ(active.active_sequence, 1U);
  EXPECT_EQ(active.last_sequence, 2U);
  EXPECT_EQ(active.result, CommandResult::rejected);
}

TEST(TrajectoryExecutor, TrackLimitViolationIsNotReportedAsStopReserveFailure)
{
  auto limited = caps();
  limited.linear_acceleration = 0.05;
  // The 0.1 m/s ramp exceeds the ordinary limit but fits the unchanged 2 m/s^2 STOP limit.
  TrajectoryExecutor executor(model(), limited, 0.01);
  executor.activate({});
  ASSERT_TRUE(executor.submit(command(executor.epoch())));
  const auto result = wait_result(executor);
  EXPECT_EQ(result.result, CommandResult::rejected);
  EXPECT_EQ(result.reason, RejectReason::limit);
  EXPECT_EQ(executor.step(3000000000LL, true, true).reference.velocity, BodyVector{});
}

}  // namespace
}  // namespace ctrl_swerve::coordinated
