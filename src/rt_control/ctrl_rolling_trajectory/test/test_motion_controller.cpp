#include "motion_fixture.hpp"
namespace ctrl_rolling_trajectory::servo
{
namespace
{
class ArbiterTest : public ::testing::Test, public Rig
{
  void SetUp() override { ASSERT_TRUE(init()); }
};
TEST_F(ArbiterTest, BadFirstDoesNotStealEitherMode)
{
  auto bad = batch();
  bad.points.back().positions[0] = 3;
  EXPECT_EQ(roll(bad), Result::Invalid);
  auto invalid = target();
  invalid.names[1] = invalid.names[0];
  EXPECT_EQ(servo(invalid), Result::Invalid);
  invalid = target();
  invalid.target.velocity[7] = .1;
  EXPECT_EQ(servo(invalid), Result::Invalid);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_EQ(count, 0U);
  ASSERT_EQ(roll(batch()), Result::Accepted);
  EXPECT_EQ(servo(target()), Result::Busy);
  EXPECT_EQ(control.state().mode, Mode::Rolling);
}
TEST_F(ArbiterTest, SimultaneousFirstCommandsHaveOneWinner)
{
  for (int round = 0; round < 50; ++round) {
    Rig rig;
    ASSERT_TRUE(rig.init());
    auto a = rig.target();
    auto b = rig.batch();
    std::atomic<unsigned> ready{0};
    Result x{}, y{};
    auto meet = [&]() {
      ++ready;
      while (ready.load() != 2U) std::this_thread::yield();
    };
    std::thread first([&] {
      meet();
      x = rig.servo(a);
    });
    std::thread second([&] {
      meet();
      y = rig.roll(b);
    });
    first.join();
    second.join();
    ASSERT_TRUE(
      (x == Result::Accepted && y == Result::Busy) || (y == Result::Accepted && x == Result::Busy));
    rig.run(15);
    EXPECT_EQ(rig.count, 15U);
    EXPECT_EQ(rig.control.state().mode, x == Result::Accepted ? Mode::Servo : Mode::Rolling);
  }
}
TEST_F(ArbiterTest, RollingReservationThroughSettlingAndStaleResend)
{
  auto b = batch();
  auto old = target();
  ASSERT_EQ(roll(b), Result::Accepted);
  run(9);
  EXPECT_EQ(servo(old), Result::Busy);
  EXPECT_EQ(control.state().command.positions, hold.positions);
  run(101);
  auto end = control.state();
  ASSERT_TRUE(end.command_held);
  EXPECT_FALSE(end.measured_stopped);
  EXPECT_EQ(end.rolling_reason, StopReason::kCompleted);
  run(8, true);
  EXPECT_EQ(servo(target()), Result::Busy);
  EXPECT_EQ(control.reserveExternal(key), Result::Busy);
  run(5);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_TRUE(control.state().measured_stopped);
  EXPECT_EQ(servo(old), Result::WrongEpoch);
  b.sequence = 500;
  EXPECT_EQ(roll(b), Result::WrongEpoch);
  key.epoch = control.epoch();
  ASSERT_EQ(servo(target()), Result::Accepted);
  run(2);
  EXPECT_GT(control.state().command.positions[0], end.command.positions[0]);
}
TEST_F(ArbiterTest, NonFinalTimeoutBrakesBeforeUnlock)
{
  auto b = batch();
  b.final = false;
  b.points.back().time_ns = 400 * ms;
  ASSERT_EQ(roll(b), Result::Accepted);
  run(202);
  EXPECT_EQ(control.state().rolling_reason, StopReason::kUpdateTimeout);
  EXPECT_EQ(servo(target()), Result::Busy);
  run(150);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_TRUE(control.state().measured_stopped);
}
TEST_F(ArbiterTest, ZeroIsNotStopAndStopIsIdempotent)
{
  ASSERT_EQ(servo(target(1, 0)), Result::Accepted);
  run(30);
  EXPECT_EQ(roll(batch()), Result::Busy);
  auto other = target(2);
  other.key.source++;
  EXPECT_EQ(servo(other), Result::WrongOwner);
  EXPECT_EQ(servo(target(2)), Result::Accepted);
  run(30);
  EXPECT_EQ(control.stop(key, 123), Result::Accepted);
  EXPECT_EQ(control.stop(key, 123), Result::Repeated);
  EXPECT_EQ(servo(target(3)), Result::Stopping);
  run(1);
  EXPECT_FALSE(control.state().command_held);
  EXPECT_EQ(roll(batch()), Result::Busy);
  run(200);
  const auto s = control.state();
  EXPECT_EQ(s.mode, Mode::Free);
  EXPECT_EQ(s.stop_id, 123U);
  EXPECT_EQ(s.stop, Stop::Finish);
  EXPECT_TRUE(s.measured_stopped);
  EXPECT_EQ(control.stop(key, 123), Result::Repeated);
}
TEST_F(ArbiterTest, InvalidOldTargetCannotResurrectAfterExpiry)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  run(81);
  EXPECT_EQ(control.state().reason, Reason::TargetExpired);
  EXPECT_EQ(roll(batch()), Result::Busy);
  run(250);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_EQ(servo(target(99)), Result::WrongEpoch);
  const auto writes = count;
  run(10);
  EXPECT_EQ(count, writes);
}

TEST_F(ArbiterTest, RetainedTaskNeedsExplicitHandoffFromConfirmedQ)
{
  auto a = target(1, .1, true);
  ASSERT_EQ(servo(a), Result::Accepted);
  run(40);
  const auto before = count;
  ASSERT_EQ(control.stop(key, 37), Result::Accepted);
  run(150);
  const auto stopped = control.state();
  ASSERT_EQ(stopped.mode, Mode::Servo);
  EXPECT_TRUE(stopped.command_held && stopped.measured_stopped && stopped.retained);
  EXPECT_EQ(control.reserveExternal(key), Result::Busy);
  EXPECT_EQ(roll(batch()), Result::Busy);
  ExecutedTrace trace;
  ASSERT_TRUE(control.trace(key, trace));
  ASSERT_EQ(trace.samples.size(), count);
  EXPECT_EQ(trace.trace_id, stopped.trace_id);
  EXPECT_EQ(trace.last_write, count);
  EXPECT_EQ(trace.names, cfg.joints);
  ASSERT_GT(trace.samples.size(), before);
  EXPECT_EQ(trace.samples.front().reference.positions, hold.positions);
  EXPECT_EQ(trace.samples.front().relative_ns, 0U);
  EXPECT_EQ(trace.samples.back().reference.velocities, Values{});
  const auto q = trace.samples.back().reference.positions;
  EXPECT_EQ(q, stopped.command.positions);
  for (std::size_t i = 0; i < trace.samples.size(); ++i) {
    const auto & p = trace.samples[i];
    EXPECT_EQ(p.write_sequence, i + 1);
    EXPECT_EQ(p.relative_ns, i * ms);
    for (std::size_t j = 7; j < 15; ++j) EXPECT_EQ(p.reference.positions[j], hold.positions[j]);
  }
  auto b = batch();
  ++b.key.epoch;
  auto transfer = [&]() { return control.handoffRolling(key, q, b, feedback.data(), 5, now); };
  EXPECT_EQ(transfer(), Result::Invalid);
  EXPECT_EQ(control.epoch(), key.epoch);
  b.points.front().positions = q;
  b.points.back().positions = hold.positions;
  ASSERT_EQ(transfer(), Result::Accepted);
  EXPECT_EQ(control.state().mode, Mode::Rolling);
  EXPECT_EQ(control.stop(key, 77), Result::WrongEpoch);
  EXPECT_EQ(servo(a), Result::WrongEpoch);
  run(120);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_EQ(control.state().command.positions, hold.positions);
}
TEST_F(ArbiterTest, RevocationBlocksHandoffEvenAfterSettling)
{
  ASSERT_EQ(servo(target(1, .05, true)), Result::Accepted);
  run(10);
  ASSERT_EQ(control.stop(key, 1), Result::Accepted);
  run(150);
  auto b = batch();
  ++b.key.epoch;
  auto q = control.state().command.positions;
  b.points.front().positions = q;
  EXPECT_EQ(control.stop(key, 2, true), Result::Accepted);
  EXPECT_EQ(control.state().stop, Stop::Revoke);
  EXPECT_NE(control.handoffRolling(key, q, b, feedback.data(), 5, now), Result::Accepted);
}
TEST_F(ArbiterTest, ServoNamesAndNonparticipatingAxes)
{
  auto a = target();
  std::swap(a.names[0], a.names[6]);
  ASSERT_EQ(servo(a), Result::Accepted);
  run(15);
  auto s = control.state();
  EXPECT_GT(s.command.positions[6], 0.);
  EXPECT_EQ(s.command.positions[0], 0.);
  EXPECT_EQ(s.first_change, 2U);
  EXPECT_EQ(s.first_write, 2U);
}
TEST_F(ArbiterTest, FaultNeverUnlocksAfterWriteFailure)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  run(5);
  const auto previous = control.state();
  result = WriteResult::Unknown;
  EXPECT_FALSE(step());
  const auto failed = control.state();
  EXPECT_EQ(failed.mode, Mode::Fault);
  EXPECT_FALSE(failed.complete);
  EXPECT_EQ(failed.writes, previous.writes);
  EXPECT_EQ(failed.command.positions, previous.command.positions);
  EXPECT_EQ(roll(batch()), Result::Fault);
  EXPECT_EQ(control.reserveExternal(key), Result::Fault);
  ExecutedTrace x;
  EXPECT_FALSE(control.trace(key, x));
  EXPECT_FALSE(init());
  ++key.epoch;
  result = WriteResult::Confirmed;
  ASSERT_TRUE(init());
  EXPECT_EQ(roll(batch()), Result::Unsettled);
  run(5);
  ASSERT_EQ(roll(batch()), Result::Accepted);
  run(10);
}
TEST_F(ArbiterTest, ExternalReservationHasNoSecondWriter)
{
  ASSERT_EQ(control.reserveExternal(key), Result::Accepted);
  EXPECT_EQ(servo(target()), Result::Busy);
  EXPECT_EQ(roll(batch()), Result::Busy);
  run(10);
  EXPECT_EQ(count, 0U);
  feedback[1].velocity[1] = .5;
  EXPECT_EQ(control.releaseExternal(key, hold, feedback.data(), 5, now), Result::Unsettled);
  feedback[1].velocity[1] = 0.;
  ASSERT_EQ(control.releaseExternal(key, hold, feedback.data(), 5, now), Result::Accepted);
  EXPECT_EQ(roll(batch()), Result::WrongEpoch);
}
TEST_F(ArbiterTest, AGapDuringSettlingRestartsTheWindow)
{
  ASSERT_EQ(roll(batch()), Result::Accepted);
  run(114);
  ++feedback.back().frame;
  run(1);
  EXPECT_EQ(control.state().mode, Mode::Rolling);
  run(4);
  EXPECT_EQ(control.state().mode, Mode::Free);
}
TEST_F(ArbiterTest, MissingStandstillAndStaleFeedbackLatchFault)
{
  ASSERT_EQ(roll(batch()), Result::Accepted);
  run(110);
  run(49, true);
  EXPECT_FALSE(step(true));
  EXPECT_EQ(control.state().mode, Mode::Fault);
  EXPECT_EQ(servo(target()), Result::Fault);
  ++key.epoch;
  ASSERT_TRUE(init());
  feedback = Rig{}.feedback;
  now = 1000 * ms;
  ASSERT_EQ(servo(target()), Result::Accepted);
  now += ms;
  feedback.back().stamp_ns -= 20 * ms;
  EXPECT_FALSE(control.update(now, feedback.back()));
  EXPECT_EQ(control.state().reason, Reason::Feedback);
}
TEST(MotionModes, DisabledAndShadowCannotWriteHardware)
{
  Rig rig;
  rig.cfg.output = Output::Disabled;
  ASSERT_TRUE(rig.init());
  EXPECT_EQ(rig.servo(rig.target()), Result::Disabled);
  EXPECT_EQ(rig.roll(rig.batch()), Result::Disabled);
  ++rig.key.epoch;
  rig.cfg.output = Output::Shadow;
  ASSERT_TRUE(rig.init());
  ASSERT_EQ(rig.servo(rig.target()), Result::Accepted);
  rig.run(25);
  EXPECT_GT(rig.control.state().command.positions[0], 0.);
  rig.control.stop(rig.key, 5);
  rig.run(200);
  EXPECT_EQ(rig.count, 0U);
  EXPECT_TRUE(rig.control.state().shadow);
  ExecutedTrace x;
  EXPECT_FALSE(rig.control.trace(rig.key, x));
}
TEST(MotionModes, CapacityReservesBrakeAndNoOverflow)
{
  Rig rig;
  rig.cfg.trace_capacity = 690;
  ASSERT_TRUE(rig.init());
  ASSERT_EQ(rig.servo(rig.target()), Result::Accepted);
  rig.run(250);
  EXPECT_EQ(rig.control.state().stop, Stop::Capacity);
  ExecutedTrace x;
  ASSERT_TRUE(rig.control.trace(rig.key, x));
  EXPECT_LE(x.samples.size(), rig.cfg.trace_capacity);
  EXPECT_EQ(x.samples.back().reference.velocities, Values{});
}
TEST_F(ArbiterTest, LateFinishCannotTurnExpiryIntoValidHandoff)
{
  ASSERT_EQ(servo(target(1, .1, true)), Result::Accepted);
  run(81);
  ASSERT_EQ(control.state().reason, Reason::TargetExpired);
  EXPECT_EQ(control.stop(key, 51), Result::Stopping);
  run(200);
  const auto s = control.state();
  ASSERT_TRUE(s.measured_stopped);
  auto b = batch();
  ++b.key.epoch;
  b.points.front().positions = s.command.positions;
  b.points.back().positions = s.command.positions;
  EXPECT_NE(
    control.handoffRolling(key, s.command.positions, b, feedback.data(), 5, now), Result::Accepted);
  EXPECT_EQ(control.epoch(), key.epoch);
}

TEST(MotionModes, ShadowNeverReportsAConfirmedWrite)
{
  for (bool use_servo : {false, true}) {
    Rig r;
    r.cfg.output = Output::Shadow;
    ASSERT_TRUE(r.init());
    ASSERT_EQ(use_servo ? r.servo(r.target()) : r.roll(r.batch()), Result::Accepted);
    r.run(30);
    const auto s = r.control.state();
    EXPECT_GT(s.command.positions[0], 0.);
    EXPECT_EQ(s.writes, 0U);
    EXPECT_EQ(s.first_write, 0U);
    EXPECT_EQ(s.predictions, 30U);
    EXPECT_EQ(s.written_sequence, 0U);
    EXPECT_EQ(r.count, 0U);
  }
}

TEST_F(ArbiterTest, FailedLookupClearsPreviousTrace)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  run(250);
  ExecutedTrace trace;
  ASSERT_TRUE(control.trace(key, trace));
  Key wrong = key;
  ++wrong.source;
  EXPECT_FALSE(control.trace(wrong, trace));
  EXPECT_FALSE(trace.complete);
  EXPECT_TRUE(trace.samples.empty());
}

TEST_F(ArbiterTest, SpliceWhileMovingHonorsLeadAndKeepsControl)
{
  auto first = batch();
  first.final = false;
  auto mid = hold;
  mid.time_ns = 100 * ms;
  mid.positions[0] += .002;
  mid.velocities[0] = .025;
  first.points = {hold, mid, hold};
  first.points.back().time_ns = 300 * ms;
  first.points.back().positions[0] += .005;
  ASSERT_EQ(roll(first), Result::Accepted);
  run(60);
  ASSERT_GT(control.state().command.velocities[0], 0.);
  auto next = batch();
  next.sequence = 27;
  next.replace_ns = first.replace_ns + mid.time_ns;
  next.points.front() = mid;
  next.points.front().time_ns = 0;
  next.points.back().positions[0] = .004;
  auto late = next;
  late.replace_ns = now + ms;
  EXPECT_EQ(roll(late), Result::Late);
  auto bad = next;
  bad.points[0].positions[0] += .001;
  EXPECT_EQ(roll(bad), Result::Invalid);
  EXPECT_EQ(control.state().received, 1U);
  ASSERT_EQ(roll(next), Result::Accepted);
  EXPECT_EQ(roll(next), Result::Stale);
  run(50);
  EXPECT_NEAR(control.state().command.positions[0], mid.positions[0], 1e-12);
  EXPECT_NEAR(control.state().command.velocities[0], .025, 1e-12);
  EXPECT_EQ(servo(target()), Result::Busy);
  run(110);
  EXPECT_EQ(control.state().rolling_reason, StopReason::kCompleted);
  EXPECT_EQ(control.state().mode, Mode::Free);
  EXPECT_DOUBLE_EQ(control.state().command.positions[0], .004);
}

TEST(MotionModes, NeitherWriterCommitsUnconfirmedCommands)
{
  for (bool use_servo : {false, true})
    for (bool braking : {false, true})
      for (auto failure : {WriteResult::Failed, WriteResult::Unknown}) {
        Rig r;
        ASSERT_TRUE(r.init());
        ASSERT_EQ(use_servo ? r.servo(r.target()) : r.roll(r.batch()), Result::Accepted);
        r.run(40);
        if (braking) {
          ASSERT_EQ(r.control.stop(r.key, 11), Result::Accepted);
          r.run(2);
        }
        auto before = r.control.state();
        ASSERT_FALSE(before.command_held);
        r.result = failure;
        EXPECT_FALSE(r.step());
        auto s = r.control.state();
        EXPECT_EQ(s.mode, Mode::Fault);
        EXPECT_EQ(s.reason, Reason::WriteFailure);
        EXPECT_EQ(s.command.positions, before.command.positions);
        EXPECT_EQ(s.writes, before.writes);
        EXPECT_FALSE(s.complete);
        EXPECT_EQ(r.servo(r.target()), Result::Fault);
        EXPECT_EQ(r.roll(r.batch()), Result::Fault);
        auto writes = r.count;
        r.run(5);
        EXPECT_EQ(r.count, writes);
      }
}

TEST_F(ArbiterTest, RepeatedSwitchesNoReplayOrUpdateAllocation)
{
  servo_test::allocations = 0;
  for (unsigned i = 0; i < 500; ++i) {
    key.epoch = control.epoch();
    permit_end = now + 10000 * ms;
    hold = control.state().command;
    hold.time_ns = 0;
    hold.accelerations.fill(0.);
    const auto stale = target();
    ASSERT_EQ(servo(stale), Result::Accepted);
    run(25);
    ASSERT_EQ(control.stop(key, 1), Result::Accepted);
    run(150);
    ASSERT_EQ(control.state().mode, Mode::Free) << i;
    ASSERT_EQ(servo(stale), Result::WrongEpoch);
    key.epoch = control.epoch();
    hold = control.state().command;
    hold.time_ns = 0;
    auto b = batch();
    b.points.back().positions[0] = 0;
    ASSERT_EQ(roll(b), Result::Accepted) << i;
    run(120);
    ASSERT_EQ(control.state().mode, Mode::Free);
    ASSERT_EQ(roll(b), Result::WrongEpoch);
    ASSERT_EQ(control.epoch(), key.epoch + 1);
  }
  EXPECT_EQ(servo_test::allocations, 0U);
}

TEST_F(ArbiterTest, LatestValidUpdateWinsAndStopPreemptsPending)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  run(20);
  const auto t = target(10, -.05);
  ASSERT_EQ(servo(t), Result::Accepted);
  auto invalid = t;
  invalid.target.sequence = 11;
  invalid.key.source++;
  EXPECT_EQ(servo(invalid), Result::WrongOwner);
  run(1);
  auto s = control.state();
  EXPECT_EQ(s.received, 10U);
  EXPECT_EQ(s.adopted, 10U);
  EXPECT_EQ(s.first_write, 21U);
  ASSERT_EQ(servo(target(12)), Result::Accepted);
  ASSERT_EQ(control.stop(key, 42, true), Result::Accepted);
  run(1);
  EXPECT_EQ(control.state().adopted, 10U);
  EXPECT_EQ(control.state().reason, Reason::Revoked);
  run(200);
  EXPECT_EQ(control.state().mode, Mode::Free);
}
TEST_F(ArbiterTest, StopBeforeFirstCycleConfirmsOnlyTheAnchor)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  ASSERT_EQ(control.stop(key, 41), Result::Accepted);
  run(10);
  const auto s = control.state();
  ASSERT_EQ(s.mode, Mode::Free);
  EXPECT_EQ(s.adopted, 0U);
  EXPECT_EQ(s.written_sequence, 0U);
  EXPECT_EQ(s.first_change, 0U);
  ExecutedTrace trace;
  ASSERT_TRUE(control.trace(key, trace));
  ASSERT_EQ(trace.samples.size(), 1U);
  EXPECT_EQ(trace.samples[0].reference.positions, hold.positions);
}

TEST_F(ArbiterTest, ConcurrentReadersNeverSeeAPartialTrace)
{
  ASSERT_EQ(servo(target()), Result::Accepted);
  std::atomic<bool> ready{false}, finished{false}, consistent{true};
  std::thread reader([&] {
    ExecutedTrace trace;
    Time last = 0;
    do {
      auto s = control.state();
      if (s.writes < last || s.adopted > s.received || s.written_sequence > s.adopted)
        consistent = false;
      last = s.writes;
      if (control.trace(key, trace)) {
        if (
          !trace.complete || trace.last_write != trace.samples.size() || trace.samples.empty() ||
          trace.samples.back().reference.velocities != Values{})
          consistent = false;
      } else if (trace.complete || !trace.samples.empty())
        consistent = false;
      ready.store(true);
    } while (!finished.load());
  });
  while (!ready.load()) std::this_thread::yield();
  for (Time j = 0; j < 15; ++j) {
    run(20);
    EXPECT_EQ(servo(target(2 + j, j % 2 ? .06 : -.06)), Result::Accepted);
  }
  EXPECT_EQ(control.stop(key, 5), Result::Accepted);
  run(200);
  finished = true;
  reader.join();
  EXPECT_TRUE(consistent);
  EXPECT_EQ(control.state().mode, Mode::Free);
  ExecutedTrace trace;
  ASSERT_TRUE(control.trace(key, trace));
  EXPECT_EQ(trace.last_write, count);
}

TEST_F(ArbiterTest, RevocationDuringBrakeSupersedesFinish)
{
  ASSERT_EQ(servo(target(1, .1, true)), Result::Accepted);
  run(30);
  ASSERT_EQ(control.stop(key, 12), Result::Accepted);
  run(2);
  ASSERT_FALSE(control.state().command_held);
  ASSERT_EQ(control.stop(key, 13, true), Result::Accepted);
  run(180);
  const auto s = control.state();
  EXPECT_EQ(s.stop, Stop::Revoke);
  EXPECT_EQ(s.stop_id, 13U);
  EXPECT_EQ(s.reason, Reason::Revoked);
  ASSERT_TRUE(s.measured_stopped);
  EXPECT_EQ(
    control.releaseTask(key, s.command.positions, feedback.data(), 5, now), Result::Accepted);
  EXPECT_EQ(control.epoch(), key.epoch + 1);
}
TEST_F(ArbiterTest, ExternalReleaseCannotInstallAnOutOfBoundsAnchor)
{
  ASSERT_EQ(control.reserveExternal(key), Result::Accepted);
  for (auto & f : feedback) f.position[0] = .99;
  hold.positions[0] = .9901;
  EXPECT_EQ(control.releaseExternal(key, hold, feedback.data(), 5, now), Result::Invalid);
  EXPECT_EQ(control.state().mode, Mode::External);
  hold.positions[0] = .99;
  EXPECT_EQ(control.releaseExternal(key, hold, feedback.data(), 5, now), Result::Accepted);
}
}  // namespace
}  // namespace ctrl_rolling_trajectory::servo
