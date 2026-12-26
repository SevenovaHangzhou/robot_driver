#include <array>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "ctrl_enable_manager/protective_stop_core.hpp"

namespace ctrl_enable_manager
{
namespace
{

TEST(ProtectiveStopCore, RequiresRegisteredGroups)
{
  ProtectiveStopCore core;
  EXPECT_FALSE(core.configure(0U));
  EXPECT_FALSE(core.requestStop());
  EXPECT_FALSE(core.configure(ProtectiveStopCore::kMaxGroups + 1U));
}

TEST(ProtectiveStopCore, StopInvalidatesGenerationAndWaitsForEveryGroup)
{
  ProtectiveStopCore core;
  ASSERT_TRUE(core.configure(3U));
  const auto before = core.motionGeneration();
  EXPECT_TRUE(core.motionAllowed(before));

  EXPECT_TRUE(core.requestStop());
  const auto stopped = core.motionGeneration();
  EXPECT_NE(stopped, before);
  EXPECT_EQ(core.state(), ProtectiveStopState::kStopping);
  EXPECT_FALSE(core.motionAllowed(before));
  EXPECT_FALSE(core.motionAllowed(stopped));
  EXPECT_FALSE(core.requestStop());

  EXPECT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kStopping);
  EXPECT_TRUE(core.reportGroup(1U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kStopping);
  EXPECT_TRUE(core.reportGroup(2U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kHeld);
  EXPECT_FALSE(core.motionAllowed(stopped));
  EXPECT_TRUE(core.releaseAllowed());

  EXPECT_TRUE(core.requestRelease());
  EXPECT_EQ(core.state(), ProtectiveStopState::kNormal);
  EXPECT_GT(core.motionGeneration(), stopped);
  EXPECT_TRUE(core.motionAllowed(core.motionGeneration()));
  EXPECT_FALSE(core.motionAllowed(stopped));
  for (std::size_t index = 0U; index < core.groupCount(); ++index) {
    EXPECT_EQ(core.groupState(index), ProtectiveStopGroupState::kUnknown);
  }
}

TEST(ProtectiveStopCore, FailureBecomesUnconfirmedAndCannotBeReleased)
{
  ProtectiveStopCore core;
  ASSERT_TRUE(core.configure(2U));
  ASSERT_TRUE(core.requestStop());
  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kHeld));
  ASSERT_TRUE(core.reportGroup(1U, ProtectiveStopGroupState::kFailed));

  EXPECT_EQ(core.state(), ProtectiveStopState::kUnconfirmed);
  EXPECT_TRUE(core.latched());
  EXPECT_FALSE(core.releaseAllowed());
  EXPECT_FALSE(core.requestRelease());
  EXPECT_EQ(core.state(), ProtectiveStopState::kUnconfirmed);

  // A late hold report cannot turn an unconfirmed stop into a releaseable one.
  EXPECT_TRUE(core.reportGroup(1U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kUnconfirmed);
}

TEST(ProtectiveStopCore, DuplicateReportsAreIdempotent)
{
  ProtectiveStopCore core;
  ASSERT_TRUE(core.configure(1U));
  ASSERT_TRUE(core.requestStop());
  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kStopping));
  EXPECT_EQ(core.state(), ProtectiveStopState::kStopping);
  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kHeld);
  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kHeld));
  EXPECT_EQ(core.state(), ProtectiveStopState::kHeld);
}

TEST(ProtectiveStopCore, HoldingLossBecomesUnconfirmed)
{
  ProtectiveStopCore core;
  ASSERT_TRUE(core.configure(1U));
  ASSERT_TRUE(core.requestStop());
  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kHeld));
  ASSERT_EQ(core.state(), ProtectiveStopState::kHeld);

  ASSERT_TRUE(core.reportGroup(0U, ProtectiveStopGroupState::kStopping));
  EXPECT_EQ(core.state(), ProtectiveStopState::kUnconfirmed);
  EXPECT_FALSE(core.releaseAllowed());
}

TEST(ProtectiveStopCore, ConcurrentStopRequestsHaveOneTransition)
{
  ProtectiveStopCore core;
  ASSERT_TRUE(core.configure(2U));
  std::atomic<unsigned> transitions{0U};
  std::vector<std::thread> callers;
  callers.reserve(16U);
  for (unsigned index = 0U; index < 16U; ++index) {
    callers.emplace_back([&]() {
      if (core.requestStop()) {
        transitions.fetch_add(1U, std::memory_order_relaxed);
      }
    });
  }
  for (auto & caller : callers) {
    caller.join();
  }
  EXPECT_EQ(transitions.load(std::memory_order_relaxed), 1U);
  EXPECT_EQ(core.state(), ProtectiveStopState::kStopping);
  EXPECT_EQ(core.motionGeneration(), ProtectiveStopCore::kInitialGeneration + 1U);
}

}  // namespace
}  // namespace ctrl_enable_manager
