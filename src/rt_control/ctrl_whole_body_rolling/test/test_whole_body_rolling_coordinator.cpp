#include <gtest/gtest.h>

#include <algorithm>

#include "ctrl_whole_body_rolling/whole_body_rolling_coordinator.hpp"

namespace ctrl_whole_body_rolling
{
namespace
{
ActivationSession session()
{
  ActivationSession value{};
  value[0] = 1U;
  return value;
}

WholeBodyCandidate candidate(
  const WholeBodyRollingCoordinator & coordinator, std::uint64_t sequence,
  bool upper_present = true, bool base_present = true)
{
  WholeBodyCandidate value{};
  value.identity = coordinator.identity();
  value.identity.sequence = sequence;
  value.identity.base_revision = coordinator.timeline_revision();
  value.upper_present = upper_present;
  value.base_present = base_present;
  value.upper_preserved = !upper_present;
  value.base_preserved = !base_present;
  value.upper_final = upper_present;
  value.base_final = base_present;
  return value;
}
}  // namespace

TEST(WholeBodyRollingCoordinatorTest, InstallsBothEnginesAsOneRevision)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  EXPECT_EQ(coordinator.install(true, false), InstallResult::engine_not_ready);
  EXPECT_EQ(coordinator.timeline_revision(), 0U);
  EXPECT_EQ(coordinator.last_consumed_sequence(), 1U);
  EXPECT_EQ(coordinator.prepare(candidate(coordinator, 2U)), InstallResult::accepted);
  EXPECT_EQ(coordinator.install(true, true), InstallResult::accepted);
  EXPECT_EQ(coordinator.timeline_revision(), 2U);
  EXPECT_FALSE(coordinator.has_pending_candidate());
}

TEST(WholeBodyRollingCoordinatorTest, IndependentSequencesDoNotConsumeEachOther)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  auto upper = candidate(coordinator, 17U, true, false);
  upper.independent = true;
  ASSERT_EQ(coordinator.prepare(upper), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);
  EXPECT_EQ(coordinator.timeline_revision(), 1U);
  auto base = candidate(coordinator, 17U, false, true);
  base.independent = true;
  ASSERT_EQ(coordinator.prepare(base), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);
  EXPECT_EQ(coordinator.timeline_revision(), 2U);
  upper.identity.base_revision = base.identity.base_revision = coordinator.timeline_revision();
  EXPECT_EQ(coordinator.prepare(upper), InstallResult::stale_sequence);
  EXPECT_EQ(coordinator.prepare(base), InstallResult::stale_sequence);
}

TEST(WholeBodyRollingCoordinatorTest, RejectsOldOrWrongRevisionWithoutChangingPlan)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);

  auto stale = candidate(coordinator, 1U);
  EXPECT_EQ(coordinator.prepare(stale), InstallResult::stale_sequence);
  auto wrong = candidate(coordinator, 2U);
  wrong.identity.base_revision = 99U;
  EXPECT_EQ(coordinator.prepare(wrong), InstallResult::invalid_identity);
  EXPECT_EQ(coordinator.timeline_revision(), 1U);
}

TEST(WholeBodyRollingCoordinatorTest, AllowsPreservingOnlyTheFinalSide)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);

  auto upper_only = candidate(coordinator, 2U, true, false);
  EXPECT_EQ(coordinator.prepare(upper_only), InstallResult::accepted);
  EXPECT_EQ(coordinator.install(true, true), InstallResult::accepted);
  EXPECT_EQ(coordinator.timeline_revision(), 2U);
}

TEST(WholeBodyRollingCoordinatorTest, RejectsAnEmptyOrPartiallyDeclaredCandidate)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  EXPECT_EQ(
    coordinator.prepare(candidate(coordinator, 1U, false, false)), InstallResult::incomplete);

  auto invalid = candidate(coordinator, 2U, true, true);
  invalid.upper_preserved = true;
  EXPECT_EQ(coordinator.prepare(invalid), InstallResult::incomplete);
}

TEST(WholeBodyRollingCoordinatorTest, StopsBothEnginesWhenOneProtectionIsReported)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);

  EngineStatus upper{EnginePhase::tracking, EngineStopCause::none};
  EngineStatus base{EnginePhase::stopping, EngineStopCause::protected_stop};
  const auto decision = coordinator.decide(upper, base);
  EXPECT_TRUE(decision.request_upper_stop);
  EXPECT_TRUE(decision.request_base_stop);
  EXPECT_EQ(decision.outcome, WholeBodyOutcome::protected_stop);
  EXPECT_EQ(decision.first_stop_side, StopSide::base);
  coordinator.request_stop(decision.first_stop_side, decision.outcome);
  const auto epoch = coordinator.identity().epoch;
  const auto later = coordinator.decide(upper, base);
  EXPECT_FALSE(later.request_upper_stop);
  EXPECT_FALSE(later.request_base_stop);
  EXPECT_EQ(later.outcome, WholeBodyOutcome::protected_stop);
  EXPECT_EQ(coordinator.identity().epoch, epoch);
}

TEST(WholeBodyRollingCoordinatorTest, PlannedCompletionDoesNotStopOtherEngine)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  ASSERT_EQ(coordinator.install(true, true), InstallResult::accepted);
  EngineStatus upper{EnginePhase::holding, EngineStopCause::planned_completion};
  EngineStatus base{EnginePhase::tracking, EngineStopCause::none};
  const auto decision = coordinator.decide(upper, base);
  EXPECT_FALSE(decision.request_upper_stop);
  EXPECT_FALSE(decision.request_base_stop);
  EXPECT_EQ(decision.outcome, WholeBodyOutcome::running);

  base = {EnginePhase::holding, EngineStopCause::planned_completion};
  EXPECT_EQ(coordinator.decide(upper, base).outcome, WholeBodyOutcome::completed);
}

TEST(WholeBodyRollingCoordinatorTest, StopInvalidatesThePendingTimeline)
{
  WholeBodyRollingCoordinator coordinator;
  ASSERT_TRUE(coordinator.begin(session(), 7U, 1U));
  ASSERT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
  coordinator.request_stop(StopSide::upper, WholeBodyOutcome::protected_stop);
  EXPECT_FALSE(coordinator.has_pending_candidate());
  EXPECT_EQ(coordinator.timeline_revision(), 0U);
  EXPECT_EQ(coordinator.outcome(), WholeBodyOutcome::protected_stop);
  EXPECT_EQ(coordinator.first_stop_side(), StopSide::upper);
  EXPECT_EQ(coordinator.identity().epoch, 2U);
  EXPECT_EQ(coordinator.prepare(candidate(coordinator, 1U)), InstallResult::accepted);
}

}  // namespace ctrl_whole_body_rolling
