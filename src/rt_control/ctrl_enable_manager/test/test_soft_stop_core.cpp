#include <gtest/gtest.h>

#include "ctrl_enable_manager/soft_stop_core.hpp"

namespace
{
using ctrl_enable_manager::SoftStopCore;
using ctrl_enable_manager::SoftStopState;

TEST(SoftStopCore, RequestIsIdempotentAndReleaseNeedsTheHold)
{
  SoftStopCore core;
  core.configure(100U);
  const auto initial = core.generation();
  EXPECT_FALSE(core.release());
  EXPECT_TRUE(core.request(10U));
  const auto stopped = core.generation();
  EXPECT_NE(stopped, initial);
  EXPECT_TRUE(core.latched());
  EXPECT_FALSE(core.request(20U));
  EXPECT_EQ(core.generation(), stopped);
  EXPECT_FALSE(core.release());

  core.evaluate(true, 30U);
  EXPECT_EQ(core.state(), SoftStopState::kHeld);
  EXPECT_TRUE(core.release());
  EXPECT_FALSE(core.latched());
  EXPECT_EQ(core.state(), SoftStopState::kNormal);
  EXPECT_NE(core.generation(), stopped);
}

TEST(SoftStopCore, TimeoutKeepsTheLatchAndLaterEvidenceStillConfirms)
{
  SoftStopCore core;
  core.configure(100U);
  ASSERT_TRUE(core.request(10U));
  core.evaluate(false, 110U);
  EXPECT_EQ(core.state(), SoftStopState::kStopping);
  core.evaluate(false, 111U);
  EXPECT_EQ(core.state(), SoftStopState::kUnconfirmed);
  EXPECT_FALSE(core.release());
  EXPECT_TRUE(core.latched());
  // A repeated request neither restarts the timer nor hides the missing confirmation.
  EXPECT_FALSE(core.request(112U));
  EXPECT_EQ(core.state(), SoftStopState::kUnconfirmed);
  core.evaluate(true, 200U);
  EXPECT_EQ(core.state(), SoftStopState::kHeld);
}

TEST(SoftStopCore, LostEvidenceBlocksReleaseAtOnce)
{
  SoftStopCore core;
  core.configure(100U);
  ASSERT_TRUE(core.request(10U));
  core.evaluate(true, 20U);
  core.evaluate(false, 21U);
  EXPECT_EQ(core.state(), SoftStopState::kUnconfirmed);
  EXPECT_FALSE(core.release());
}

TEST(SoftStopCore, EvidenceWithoutALatchChangesNothing)
{
  SoftStopCore core;
  core.evaluate(true, 1U);
  core.evaluate(false, 2U);
  EXPECT_EQ(core.state(), SoftStopState::kNormal);
  EXPECT_FALSE(core.latched());
}
}  // namespace
