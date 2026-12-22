#include <gtest/gtest.h>

#include "ctrl_whole_body_rolling/rolling_authority.hpp"
#include "robot_system_interfaces/msg/error_code.hpp"

namespace ctrl_whole_body_rolling
{
namespace
{
using Request = RollingAuthority::Request;
using Slot = RollingAuthority::Slot;
using Source = RollingAuthority::Source;
using Code = robot_system_interfaces::msg::ErrorCode;

class RollingAuthorityTest : public ::testing::Test
{
protected:
  RollingAuthority authority;
  RollingAuthority::Readiness state{4, true, false, false, true, true};
  Source motion{Slot::MOTION, {1}}, navigation{Slot::NAVIGATION, {2}}, other{Slot::MOTION, {3}};
  ActivationSession session{11};
  std::uint8_t id{};
  void SetUp() override { authority.activate(session); }
  Request request(std::uint8_t scope, std::uint8_t action = Request::ACQUIRE)
  {
    Request r;
    r.activation_session.uuid = session;
    r.request_id.uuid[0] = ++id;
    r.operation = action;
    r.scope = scope;
    if (scope & Slot::BASE) {
      r.expected_base_generation = authority.base().generation;
    }
    if (scope & Slot::UPPER) {
      r.expected_upper_generation = authority.upper().generation;
    }
    return r;
  }
  auto run(const Request & r, const Source & source)
  {
    RollingAuthority::Response result;
    authority.manage(r, source, state, result);
    EXPECT_EQ(result.accepted, result.error.code == Code::SUCCESS);
    EXPECT_EQ(result.error.retryable, result.error.code == Code::NOT_READY);
    return result;
  }
};

TEST_F(RollingAuthorityTest, NoClaimFromMissingIdentityWrongDomainOrWrongActivation)
{
  EXPECT_TRUE(run({}, {}).accepted);
  EXPECT_EQ(run(request(Slot::UPPER), {}).error.code, Code::SAFETY_DENIED);
  EXPECT_EQ(run(request(Slot::UPPER), navigation).error.code, Code::SAFETY_DENIED);
  EXPECT_EQ(run(request(Slot::BASE), motion).error.code, Code::SAFETY_DENIED);
  EXPECT_EQ(run(request(Slot::WHOLE_BODY), navigation).error.code, Code::SAFETY_DENIED);
  auto bad = request(Slot::WHOLE_BODY);
  bad.request_id.uuid = {};
  EXPECT_EQ(run(bad, motion).error.code, Code::INVALID_GOAL);
  bad = request(Slot::UPPER);
  bad.expected_base_generation = 6;
  EXPECT_EQ(run(bad, motion).error.code, Code::INVALID_GOAL);
  bad = request(Slot::WHOLE_BODY);
  ++bad.activation_session.uuid[0];
  EXPECT_EQ(run(bad, motion).error.code, Code::VERSION_MISMATCH);
  EXPECT_EQ(authority.upper().generation, 0U);
  EXPECT_EQ(authority.base().generation, 0U);
}

TEST_F(RollingAuthorityTest, IndependentOwnersAndAllOrNeitherHandoff)
{
  const auto chassis = run(request(Slot::BASE), navigation);
  ASSERT_TRUE(chassis.accepted);
  const auto overlap = run(request(Slot::WHOLE_BODY), motion);
  EXPECT_EQ(overlap.error.code, Code::GOAL_REJECTED);
  EXPECT_EQ(overlap.upper, chassis.upper);
  EXPECT_EQ(overlap.base, chassis.base);
  const auto arms = run(request(Slot::UPPER), motion);
  ASSERT_TRUE(arms.accepted);
  EXPECT_TRUE(authority.permits(motion, Slot::UPPER, arms.upper.generation));
  EXPECT_TRUE(authority.permits(navigation, Slot::BASE, chassis.base.generation));
  EXPECT_FALSE(authority.permits(motion, Slot::WHOLE_BODY, arms.upper.generation));
  EXPECT_FALSE(run(request(Slot::UPPER, Request::RELEASE), other).accepted);
  ASSERT_TRUE(run(request(Slot::UPPER, Request::RELEASE), motion).accepted);
  ASSERT_TRUE(run(request(Slot::BASE, Request::RELEASE), navigation).accepted);
  const auto combined = run(request(Slot::WHOLE_BODY), motion);
  ASSERT_TRUE(combined.accepted);
  EXPECT_EQ(combined.upper, combined.base);
  EXPECT_GT(combined.upper.generation, arms.upper.generation);
  EXPECT_FALSE(authority.permits(motion, Slot::UPPER, combined.upper.generation));
  EXPECT_FALSE(authority.permits(navigation, Slot::BASE, chassis.base.generation));
  EXPECT_FALSE(authority.permits(other, Slot::WHOLE_BODY, combined.upper.generation));
  EXPECT_TRUE(authority.permits(motion, Slot::WHOLE_BODY, combined.upper.generation));
  EXPECT_FALSE(run(request(Slot::UPPER, Request::RELEASE), motion).accepted);
  EXPECT_EQ(authority.upper(), combined.upper);
  EXPECT_EQ(authority.base(), combined.base);
}

TEST_F(RollingAuthorityTest, RetryDoesNotGrantAgainAndReleaseFencesBothResources)
{
  const auto acquire = request(Slot::WHOLE_BODY);
  const auto grant = run(acquire, motion);
  ASSERT_TRUE(grant.accepted);
  ++state.epoch;
  state.pending = true;
  const auto duplicate = run(acquire, motion);
  EXPECT_TRUE(duplicate.accepted);
  EXPECT_EQ(duplicate.upper.generation, grant.upper.generation);
  EXPECT_EQ(duplicate.upper.epoch, state.epoch);
  EXPECT_FALSE(run(acquire, other).accepted);
  auto altered = acquire;
  altered.operation = Request::RELEASE;
  EXPECT_EQ(run(altered, motion).error.code, Code::INVALID_GOAL);
  const auto release = request(Slot::WHOLE_BODY, Request::RELEASE);
  EXPECT_EQ(run(release, motion).error.code, Code::NOT_READY);
  state.pending = false;
  state.base_held = false;
  EXPECT_FALSE(run(release, motion).accepted);
  state.base_held = true;
  state.upper_held = false;
  EXPECT_FALSE(run(release, motion).accepted);
  state.upper_held = true;
  state.fault = true;
  EXPECT_FALSE(run(release, motion).accepted);
  state.fault = false;
  state.fresh = false;
  EXPECT_FALSE(run(release, motion).accepted);
  EXPECT_TRUE(authority.permits(motion, Slot::WHOLE_BODY, grant.upper.generation));
  state.fresh = true;
  const auto released = run(release, motion);
  ASSERT_TRUE(released.accepted);
  EXPECT_EQ(released.upper.owner, Slot::NONE);
  EXPECT_EQ(released.upper, released.base);
  EXPECT_EQ(run(release, motion).upper, released.upper);
  EXPECT_EQ(run(acquire, motion).error.code, Code::VERSION_MISMATCH);
  const auto next = run(request(Slot::WHOLE_BODY), motion);
  ASSERT_TRUE(next.accepted);
  EXPECT_FALSE(authority.permits(motion, Slot::WHOLE_BODY, grant.upper.generation));
  EXPECT_TRUE(authority.permits(motion, Slot::WHOLE_BODY, next.upper.generation));
  authority.deactivate();
  EXPECT_FALSE(authority.permits(motion, Slot::WHOLE_BODY, next.upper.generation));
  EXPECT_FALSE(run({}, {}).accepted);
  authority.activate({22});
  EXPECT_EQ(run(acquire, motion).error.code, Code::VERSION_MISMATCH);
}
}  // namespace
}  // namespace ctrl_whole_body_rolling
