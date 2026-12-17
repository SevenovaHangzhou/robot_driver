#include "servo_groups_fixture.hpp"

namespace ctrl_rolling_trajectory::servo
{
TEST(ServoGroups, SingleArmUsesOnlyNamedJoints)
{
  for (const auto g : {Group::Left, Group::Right}) {
    GroupRig r;
    ASSERT_TRUE(r.init());
    auto in = r.single(g);
    auto bad = in;
    bad.names[0] = r.cfg.joints[g == Group::Left ? 0 : 7];
    EXPECT_EQ(r.servo(bad), Result::Invalid);
    bad = in;
    bad.names[7] = r.cfg.joints[7];
    EXPECT_EQ(r.servo(bad), Result::Invalid);
    std::swap(in.names[0], in.names[6]);
    ASSERT_EQ(r.servo(in), Result::Accepted);
    r.run(25);
    const auto s = r.control.state();
    EXPECT_EQ(s.group, g);
    EXPECT_EQ(r.servo(r.pair(2)), Result::WrongOwner);
    EXPECT_EQ(r.control.holdSide(r.key, Side::Right, 42), Result::Invalid);
    for (std::size_t i = 0; i < kAxisCount; ++i)
      EXPECT_EQ(s.command.positions[i] != r.hold.positions[i], i == (g == Group::Left ? 13U : 6U));
    ASSERT_EQ(r.control.stop(r.key, 3), Result::Accepted);
    r.run(100);
    EXPECT_EQ(r.control.state().mode, Mode::Free);
  }
}
TEST(ServoGroups, NoImplicitPairPolicyOrSharedBox)
{
  GroupRig r;
  r.cfg.limits.max_pair_skew_ns = 0;
  ASSERT_TRUE(r.init());
  EXPECT_EQ(r.servo(r.pair(1)), Result::Unsettled);
  auto x = r.pair(1);
  x.permission.group = Group::SharedBox;
  EXPECT_EQ(r.servo(x), Result::Invalid);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
  EXPECT_EQ(r.count, 0U);
}
TEST(ServoGroups, FirstFrameIsAllOrNothing)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  auto x = r.pair(1);
  x.names[13] = x.names[0];
  EXPECT_EQ(r.servo(x), Result::Invalid);
  x = r.pair(1);
  x.target.velocity.back() = .1;
  EXPECT_EQ(r.servo(x), Result::Invalid);
  x = r.pair(1);
  x.permission.hold_timeout_ns = 0;
  EXPECT_EQ(r.servo(x), Result::Unsettled);
  x = r.pair(1);
  x.permission.bindings[1].permit = 0;
  EXPECT_EQ(r.servo(x), Result::Unsettled);
  x = r.pair(1);
  x.target.sources[0].session++;
  EXPECT_EQ(r.servo(x), Result::Invalid);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
  EXPECT_EQ(r.control.holdSide(r.key, Side::Left, 7), Result::Invalid);
  ASSERT_EQ(r.servo(r.pair(1)), Result::Accepted);
  EXPECT_EQ(r.servo(r.single(Group::Left, 2)), Result::WrongOwner);
  EXPECT_EQ(r.roll(r.batch()), Result::Busy);
}
TEST(ServoGroups, InvalidPeerDoesNotAdvanceEitherFloor)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.servo(r.pair(1)), Result::Accepted);
  r.run(10);
  for (std::size_t i = 0; i < 2; ++i) {
    auto x = r.pair(2);
    x.target.sources[i].sequence = 1;
    EXPECT_EQ(r.servo(x), Result::Stale);
    x = r.pair(2);
    x.target.sources[i].stamp_ns -= 3 * ms;
    EXPECT_EQ(r.servo(x), Result::Invalid);
    x = r.pair(2);
    x.target.sources[i].valid_until_ns = r.now;
    EXPECT_EQ(r.servo(x), Result::Invalid);
    x = r.pair(2);
    x.target.sources[i].stamp_ns++;
    EXPECT_EQ(r.servo(x), Result::Invalid);
    x = r.pair(2);
    x.target.sources[i].calibration++;
    EXPECT_EQ(r.servo(x), Result::Invalid);
    x = r.pair(2);
    x.target.sources[i].permit++;
    EXPECT_EQ(r.servo(x), Result::Invalid);
    x = r.pair(2);
    x.permission.bindings[i].permit_end_ns++;
    EXPECT_EQ(r.servo(x), Result::WrongOwner);
  }
  EXPECT_EQ(r.control.state().received, 1U);
  auto x = r.pair(2);
  x.target.sources[0].stamp_ns -= 2 * ms;
  x.target.sources[1].sequence = 11;
  ASSERT_EQ(r.servo(x), Result::Accepted);
  r.run(1);
  auto s = r.control.state();
  EXPECT_EQ(s.adopted_sources[0].sequence, 2U);
  EXPECT_EQ(s.adopted_sources[1].sequence, 11U);
  EXPECT_EQ(s.age_ns, 3 * ms);
}
TEST(ServoGroups, EarliestExpiryWinsDespiteFreshOtherSide)
{
  for (std::size_t i = 0; i < 2; ++i) {
    GroupRig r;
    ASSERT_TRUE(r.init());
    auto x = r.pair(1);
    x.target.sources[i].valid_until_ns = r.now + 20 * ms;
    ASSERT_EQ(r.servo(x), Result::Accepted);
    r.run(19);
    x = r.pair(2);
    x.target.sources[i].sequence = 1;
    EXPECT_EQ(r.servo(x), Result::Stale);
    r.run(1);
    EXPECT_EQ(r.control.state().reason, Reason::TargetExpired);
    r.run(100);
    EXPECT_EQ(r.control.state().mode, Mode::Free);
    EXPECT_EQ(r.control.state().received, 1U);
  }
}
TEST(ServoGroups, ShorterPermitBoundsGroupBrake)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  auto x = r.pair(1);
  x.permission.bindings[1].permit_end_ns = r.now + 55 * ms;
  ASSERT_EQ(r.servo(x), Result::Accepted);
  r.run(54);
  EXPECT_EQ(r.control.state().reason, Reason::Permit);
  EXPECT_TRUE(r.control.state().measured_stopped);
}

TEST(ServoGroups, SideHoldIsOwnedAndNeedsFreshPairAfterMeasuredStop)
{
  for (auto side : {Side::Right, Side::Left}) {
    const bool right = side == Side::Right;
    const auto held = right ? 0U : 7U, peer = right ? 7U : 0U;
    GroupRig r;
    ASSERT_TRUE(r.init());
    servo_test::allocations = 0;
    ASSERT_EQ(r.servo(r.pair(1)), Result::Accepted);
    r.run(55);
    auto bad = r.key;
    ++bad.source;
    EXPECT_EQ(r.control.holdSide(bad, side, 7), Result::WrongOwner);
    EXPECT_EQ(r.control.holdSide(r.key, Side::None, 7), Result::Invalid);
    ASSERT_EQ(r.control.holdSide(r.key, side, 7), Result::Accepted);
    EXPECT_EQ(r.control.holdSide(r.key, side, 7), Result::Repeated);
    EXPECT_EQ(r.control.holdSide(r.key, side, 8), Result::Invalid);
    EXPECT_EQ(r.control.holdSide(r.key, right ? Side::Left : Side::Right, 7), Result::Invalid);
    EXPECT_EQ(r.servo(r.pair(2)), Result::Invalid);
    auto zero = r.pair(2, 0., 0., side, 7);
    auto bad_stage = zero;
    bad_stage.target.sources[right ? 0 : 1].stage = Stage::Tracking;
    EXPECT_EQ(r.servo(bad_stage), Result::Invalid);
    auto move = zero;
    move.target.velocity[peer] = .02;
    EXPECT_EQ(r.servo(move), Result::Invalid);
    ASSERT_EQ(r.servo(zero), Result::Accepted);
    for (int i = 0; i < 60 && !r.control.state().hold.measured_stopped; ++i) ASSERT_TRUE(r.step());
    auto s = r.control.state();
    ASSERT_EQ(s.reason, Reason::None);
    EXPECT_EQ(s.hold.request_id, 7U);
    ASSERT_TRUE(s.hold.command_held);
    ASSERT_TRUE(s.hold.measured_stopped);
    EXPECT_FALSE(s.command_held);
    EXPECT_EQ(s.mode, Mode::Servo);
    EXPECT_EQ(s.written_sequence, 1U);
    EXPECT_EQ(s.hold.confirmed_ns, r.now);
    auto q = s.command.positions[held];
    move = r.pair(3, 0., 0., side, 7);
    move.target.velocity[peer] = .02;
    EXPECT_EQ(r.servo(move), Result::Invalid);
    r.run(2);
    move = r.pair(3, 0., 0., side, 7);
    move.target.velocity[peer] = .02;
    auto old = move;
    old.target.sources[right ? 0 : 1].stamp_ns = s.hold.confirmed_ns;
    EXPECT_EQ(r.servo(old), Result::Invalid);
    auto thaw = move;
    thaw.target.velocity[held] = .01;
    EXPECT_EQ(r.servo(thaw), Result::Invalid);
    ASSERT_EQ(r.servo(move), Result::Accepted);
    r.run(40);
    s = r.control.state();
    EXPECT_EQ(s.command.positions[held], q);
    EXPECT_EQ(s.command.velocities[held], 0.);
    EXPECT_GT(s.command.velocities[peer], 0.);
    EXPECT_EQ(s.written_sequence, 3U);
    EXPECT_EQ(s.command.positions[14], r.hold.positions[14]);
    ASSERT_EQ(r.control.stop(r.key, 9), Result::Accepted);
    r.run(100);
    EXPECT_EQ(r.control.state().mode, Mode::Free);
    EXPECT_EQ(r.control.state().command.positions[held], q);
    EXPECT_EQ(servo_test::allocations, 0U);
  }
}
TEST(ServoGroups, FasterPeerCannotDelaySideBrake)
{
  Time duration = 0;
  for (double left : {0., .25}) {
    GroupRig r;
    ASSERT_TRUE(r.init());
    ASSERT_EQ(r.servo(r.pair(1, .01, left)), Result::Accepted);
    r.run(55);
    ASSERT_EQ(r.control.holdSide(r.key, Side::Right, 1), Result::Accepted);
    ASSERT_EQ(r.servo(r.pair(2, 0., 0., Side::Right, 1)), Result::Accepted);
    auto start = r.now;
    for (int i = 0; i < 60 && !r.control.state().hold.command_held; ++i) ASSERT_TRUE(r.step());
    ASSERT_TRUE(r.control.state().hold.command_held);
    if (!duration) duration = r.now - start;
    EXPECT_EQ(r.now - start, duration);
    if (left > 0.) {
      EXPECT_GT(r.control.state().command.velocities[7], 0.);
    }
  }
}
TEST(ServoGroups, MovingSideTimesOutWithoutFalseReceipt)
{
  GroupRig r;
  r.cfg.settle_timeout_ns = 20 * ms;
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.servo(r.pair(1, 0., 0.)), Result::Accepted);
  r.run(3);
  ASSERT_EQ(r.control.holdSide(r.key, Side::Right, 3), Result::Accepted);
  r.run(12, true);
  EXPECT_TRUE(r.control.state().hold.command_held);
  EXPECT_FALSE(r.control.state().hold.measured_stopped);
  EXPECT_EQ(r.servo(r.pair(2, 0., -.04, Side::Right, 3)), Result::Invalid);
  r.run(10, true);
  EXPECT_EQ(r.control.state().reason, Reason::HoldTimeout);
  r.run(12);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
}
TEST(ServoGroups, DriftOrGapRevokesConfirmedHold)
{
  for (bool gap : {true, false}) {
    GroupRig r;
    ASSERT_TRUE(r.init());
    ASSERT_EQ(r.servo(r.pair(1, 0., 0.)), Result::Accepted);
    r.run(3);
    ASSERT_EQ(r.control.holdSide(r.key, Side::Right, 3), Result::Accepted);
    r.run(10);
    ASSERT_TRUE(r.control.state().hold.measured_stopped);
    ASSERT_EQ(r.servo(r.pair(2, 0., .04, Side::Right, 3)), Result::Accepted);
    r.run(30);
    ASSERT_GT(r.control.state().command.velocities[7], 0.);
    if (gap) ++r.feedback.back().frame;
    ASSERT_TRUE(r.step(!gap));
    EXPECT_FALSE(r.control.state().hold.measured_stopped);
    EXPECT_EQ(r.control.state().reason, Reason::HoldLost);
    EXPECT_EQ(r.servo(r.pair(3, 0., .04, Side::Right, 3)), Result::Stopping);
    r.run(100);
    EXPECT_EQ(r.control.state().mode, Mode::Free);
    EXPECT_EQ(r.control.state().command.velocities, Values{});
  }
}
TEST(ServoGroups, RevokeStopsBothDuringSideBrake)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.servo(r.pair(1)), Result::Accepted);
  r.run(45);
  ASSERT_EQ(r.control.holdSide(r.key, Side::Left, 1), Result::Accepted);
  r.run(7);
  ASSERT_EQ(r.control.stop(r.key, 2, true), Result::Accepted);
  EXPECT_EQ(r.control.holdSide(r.key, Side::Left, 1), Result::Stopping);
  r.run(120);
  EXPECT_EQ(r.control.state().reason, Reason::Revoked);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
  EXPECT_EQ(r.control.state().command.velocities, Values{});
}
TEST(ServoGroups, WholeTraceHandsOffFromConfirmedQOnly)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  auto t = r.pair(1, 0., 0., Side::None, 0, true);
  for (std::size_t i = 0; i < kBothAxes; ++i) t.target.velocity[i] = .002 * double(i + 1);
  std::reverse(t.names.begin(), t.names.end());
  ASSERT_EQ(r.servo(t), Result::Accepted);
  r.run(50);
  auto s = r.control.state();
  for (std::size_t i = 0; i < kBothAxes; ++i)
    EXPECT_DOUBLE_EQ(s.command.velocities[i], .002 * double(kBothAxes - i));
  ASSERT_EQ(r.control.stop(r.key, 4), Result::Accepted);
  r.run(100);
  s = r.control.state();
  ASSERT_TRUE(s.retained && s.complete && s.measured_stopped);
  ExecutedTrace trace;
  ASSERT_TRUE(r.control.trace(r.key, trace));
  EXPECT_EQ(trace.group, Group::IndependentBoxes);
  EXPECT_EQ(trace.samples.size(), r.count);
  EXPECT_EQ(trace.samples.front().reference.positions, r.hold.positions);
  const auto q = trace.samples.back().reference.positions;
  EXPECT_EQ(s.command.positions, q);
  for (const auto & sample : trace.samples)
    EXPECT_EQ(sample.reference.positions.back(), r.hold.positions.back());
  auto b = r.batch();
  ++b.key.epoch;
  b.points.front().positions = q;
  b.points.back().positions = r.hold.positions;
  b.points.back().time_ns = 250 * ms;
  ASSERT_EQ(r.control.handoffRolling(r.key, q, b, r.feedback.data(), 5, r.now), Result::Accepted);
  EXPECT_EQ(r.servo(r.pair(2)), Result::WrongEpoch);
  EXPECT_EQ(r.control.stop(r.key, 6), Result::WrongEpoch);
  r.run(300);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
  EXPECT_EQ(r.control.state().command.positions, r.hold.positions);
}

TEST(ServoGroups, CannotDisguiseOneSideOfPairAsSingle)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  auto single = r.single(Group::Right);
  single.target.sources = r.pair(1).target.sources;
  EXPECT_EQ(r.servo(single), Result::Invalid);
  single = r.single(Group::Left);
  single.permission.bindings = r.pair(1).permission.bindings;
  EXPECT_EQ(r.servo(single), Result::Invalid);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
}

TEST(ServoGroups, LostPeerCannotBeRevivedByOverwritingLatestFrame)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  auto in = r.pair(1);
  in.target.sources[0].valid_until_ns = r.now + 10 * ms;
  ASSERT_EQ(r.servo(in), Result::Accepted);
  r.run(9);
  r.now += ms;
  ASSERT_EQ(r.servo(r.pair(2)), Result::Accepted);
  r.now += 1;
  ASSERT_EQ(r.servo(r.pair(3)), Result::Accepted);
  ASSERT_TRUE(r.step(false, ms - 1));
  EXPECT_EQ(r.control.state().reason, Reason::TargetExpired);
  EXPECT_EQ(r.control.state().adopted, 1U);
  r.run(100);
  EXPECT_EQ(r.control.state().mode, Mode::Free);
}
TEST(ServoGroups, UnknownWriteDuringPauseNeverConfirmsOrExports)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.servo(r.pair(1, 0., 0.)), Result::Accepted);
  r.run(5);
  ASSERT_EQ(r.control.holdSide(r.key, Side::Left, 4), Result::Accepted);
  r.result = WriteResult::Unknown;
  EXPECT_FALSE(r.step());
  auto s = r.control.state();
  EXPECT_EQ(s.mode, Mode::Fault);
  EXPECT_EQ(s.reason, Reason::WriteFailure);
  EXPECT_FALSE(s.hold.command_held);
  EXPECT_FALSE(s.hold.measured_stopped);
  ExecutedTrace trace;
  EXPECT_FALSE(r.control.trace(r.key, trace));
}
TEST(ServoGroups, RevokeAfterSideAckBlocksRollingTransfer)
{
  GroupRig r;
  ASSERT_TRUE(r.init());
  ASSERT_EQ(r.servo(r.pair(1, 0., 0., Side::None, 0, true)), Result::Accepted);
  r.run(3);
  ASSERT_EQ(r.control.holdSide(r.key, Side::Left, 8), Result::Accepted);
  r.run(10);
  ASSERT_TRUE(r.control.state().hold.measured_stopped);
  ASSERT_EQ(r.servo(r.pair(2, .02, 0., Side::Left, 8, true)), Result::Accepted);
  r.run(20);
  ASSERT_EQ(r.control.stop(r.key, 9, true), Result::Accepted);
  r.run(100);
  auto s = r.control.state();
  EXPECT_EQ(s.reason, Reason::Revoked);
  EXPECT_TRUE(s.measured_stopped);
  auto b = r.batch();
  ++b.key.epoch;
  b.points.front().positions = s.command.positions;
  EXPECT_EQ(
    r.control.handoffRolling(r.key, s.command.positions, b, r.feedback.data(), 5, r.now),
    Result::WrongOwner);
}
}  // namespace ctrl_rolling_trajectory::servo
