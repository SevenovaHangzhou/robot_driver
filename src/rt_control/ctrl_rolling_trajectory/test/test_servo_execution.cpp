#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <new>
#include <cstdlib>
#include "servo_execution.hpp"
#include "ctrl_rolling_trajectory/rolling_execution.hpp"
#include <cstdio>

#include "servo_allocations.hpp"
using servo_test::allocations;
using servo_test::tracking;
namespace ctrl_rolling_trajectory::servo
{
namespace
{
constexpr Time ms = 1'000'000;
class ServoTest : public ::testing::Test
{
protected:
  ServoExecution e;
  Limits l;
  Session s;
  JointPoint hold;
  Time now = 1000 * ms;
  Feedback f;
  WriteResult result = WriteResult::Confirmed;
  Time writes = 0;
  void SetUp() override
  {
    // Deliberately synthetic; these are not deployment parameters.
    for (auto & a : l.motion.axes) a = {-1., 1., 1., 1., 4., 4., 4., 4., .01, .01};
    l.stop.deceleration.fill(4.);
    l.stop.jerk.fill(160.);
    l.stop.lift.back() = true;
    l.motion_jerk.fill(80.);
    l.tracking_error.fill(.1);
    l.anchor_error.fill(.01);
    l.settled_velocity.fill(.0001);
    l.sample_travel.fill(.2);
    l.min_period_ns = ms / 2;
    l.max_period_ns = 2 * ms;
    l.max_feedback_age_ns = 10 * ms;
    l.max_feedback_gap_ns = 2 * ms;
    l.max_source_age_ns = 200 * ms;
    l.watchdog_ns = 100 * ms;
    l.settle_ns = 4 * ms;
    s.owner = 1;
    s.id = 2;
    s.epoch = 3;
    s.permit = 4;
    s.model = 5;
    s.calibration = 6;
    s.payload = 7;
    s.scene = 8;
    s.valid_until_ns = now + 3000 * ms;
    s.lower.fill(-.98);
    s.upper.fill(.98);
    hold.positions[7] = .12;
    hold.positions[14] = -.25;
    f = {10, now, hold.positions, {}};
  }
  std::array<Feedback, 5> window() const
  {
    std::array<Feedback, 5> frames{};
    for (std::size_t i = 0; i < frames.size(); ++i) {
      frames[i] = f;
      const auto offset = frames.size() - 1U - i;
      frames[i].frame -= offset;
      frames[i].stamp_ns -= offset * ms;
    }
    return frames;
  }
  bool start()
  {
    const auto frames = window();
    if (!e.configure(l) || !e.acquire(s, hold, frames.data(), frames.size(), now)) return false;
    writes = 0;
    return true;
  }
  Target target(Time n, double v, Time ttl = 80 * ms) const
  {
    Target t{s.owner,    s.epoch, s.id,          s.permit,  n,      n, now, now + ttl, f.frame, {},
             f.position, s.model, s.calibration, s.payload, s.scene};
    t.velocity[0] = v;
    return t;
  }
  static WriteResult writer(void * ctx, Time cycle, const JointPoint &) noexcept
  {
    auto & self = *static_cast<ServoTest *>(ctx);
    return ++self.writes == cycle ? self.result : WriteResult::Failed;
  }
  bool step(Time dt = ms, bool follow = true)
  {
    now += dt;
    if (follow) f = {f.frame + 1, now, e.status().command.positions, e.status().command.velocities};
    return e.tick(now, f, writer, this);
  }
  void finish()
  {
    for (int i = 0; i < 500 && !e.status().settled; ++i) ASSERT_TRUE(step());
    ASSERT_EQ(e.status().phase, Phase::Held);
    ASSERT_TRUE(e.status().settled);
    ASSERT_EQ(e.status().command.velocities, Values{});
    ASSERT_EQ(e.status().command.accelerations, Values{});
  }
};

TEST_F(ServoTest, StandstillRequiresAnUnbrokenWindow)
{
  ASSERT_TRUE(e.configure(l));
  auto frames = window();
  frames[2].velocity[2] = .1;
  EXPECT_FALSE(e.acquire(s, hold, frames.data(), frames.size(), now));
  frames = window();
  ++frames[2].frame;
  EXPECT_FALSE(e.acquire(s, hold, frames.data(), frames.size(), now));
  frames = window();
  ASSERT_TRUE(e.acquire(s, hold, frames.data(), frames.size(), now));
  e.requestStop();
  for (int i = 0; i < 5; ++i) ASSERT_TRUE(step());
  ++f.frame;  // Skip a feedback frame just before the window would close.
  ASSERT_TRUE(step());
  EXPECT_FALSE(e.status().settled);
  EXPECT_FALSE(e.release(s.owner, s.epoch, f, now));
  finish();
  EXPECT_TRUE(e.release(s.owner, s.epoch, f, now));
}

TEST_F(ServoTest, StepReverseAndJitterFreezeOtherAxes)
{
  ASSERT_TRUE(start());
  for (Time i = 0; i < 480; ++i) {
    if (i % 20 == 0) {
      ASSERT_EQ(e.submit(target(i + 1, i < 200 ? .2 : -.2), f, now), Acceptance::Accepted);
    }
    auto previous = e.status().command;
    const Time dt = i % 2 ? ms / 2 : ms * 3 / 2;
    ASSERT_TRUE(step(dt));
    const auto & x = e.status().command;
    ASSERT_EQ(e.status().phase, Phase::Tracking)
      << i << " reason " << static_cast<int>(e.status().reason);
    if (i == 0) {
      EXPECT_NEAR(x.positions[0], 80. * std::pow(.0015, 3) / 6., 1.e-15);
      EXPECT_EQ(e.status().first_written, 1U);
    }
    ASSERT_LE(std::abs(x.accelerations[0]), 4.);
    ASSERT_LE(
      std::abs(x.accelerations[0] - previous.accelerations[0]),
      80. * static_cast<double>(dt) * 1.e-9 + 1.e-12);
    EXPECT_LE(std::abs(x.velocities[0]), .2 + 1.e-12);
    for (std::size_t j = 7; j < 15; ++j) {
      EXPECT_EQ(x.positions[j], hold.positions[j]);
      EXPECT_EQ(x.velocities[j], 0.);
      EXPECT_EQ(x.accelerations[j], 0.);
    }
    if (i == 180) {
      EXPECT_NEAR(x.velocities[0], .2, 1.e-12);
    }
  }
  EXPECT_NEAR(e.status().command.velocities[0], -.2, 1.e-12);
  e.requestStop();
  finish();
}
TEST_F(ServoTest, OnlyLatestValidTargetWins)
{
  ASSERT_TRUE(start());
  auto a = target(1, .1);
  ASSERT_EQ(e.submit(a, f, now), Acceptance::Accepted);
  ++now;
  auto b = target(2, -.1);
  ASSERT_EQ(e.submit(b, f, now), Acceptance::Accepted);
  EXPECT_EQ(e.submit(a, f, now), Acceptance::Stale);
  EXPECT_EQ(e.submit(b, f, now), Acceptance::Stale);
  ++now;
  auto c = target(3, .2);
  c.velocity[14] = .1;
  EXPECT_EQ(e.submit(c, f, now), Acceptance::Invalid);
  c.velocity[14] = 0.;
  c.velocity[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(e.submit(c, f, now), Acceptance::Invalid);
  c.velocity[0] = 1.1;
  EXPECT_EQ(e.submit(c, f, now), Acceptance::Speed);
  c.velocity[0] = .1;
  ++c.permit;
  EXPECT_EQ(e.submit(c, f, now), Acceptance::Identity);
  --c.permit;
  c.measured_anchor[0] = .9;
  EXPECT_EQ(e.submit(c, f, now), Acceptance::Anchor);
  EXPECT_EQ(e.received(), 2U);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().adopted, 2U);
  EXPECT_EQ(e.status().written_sequence, 2U);
  EXPECT_LT(e.status().command.positions[0], 0.);
}
TEST_F(ServoTest, ExpiredBeforeFirstTickCannotMove)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .1, ms), f, now), Acceptance::Accepted);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().reason, Reason::TargetExpired);
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_EQ(e.status().command.positions, hold.positions);
  EXPECT_EQ(e.status().adopted, 0U);
  EXPECT_EQ(e.status().first_written, 0U);
}
TEST_F(ServoTest, DuplicatesCannotExtendDeadline)
{
  ASSERT_TRUE(start());
  auto t = target(1, .15, 30 * ms);
  ASSERT_EQ(e.submit(t, f, now), Acceptance::Accepted);
  for (int i = 0; i < 30; ++i) {
    ++t.sequence;
    EXPECT_EQ(e.submit(t, f, now), Acceptance::Stale);
    ASSERT_TRUE(step());
  }
  EXPECT_EQ(e.status().phase, Phase::Stopping);
  EXPECT_EQ(e.status().reason, Reason::TargetExpired);
  EXPECT_EQ(e.submit(target(99, .2), f, now), Acceptance::Inactive);
  finish();
}
TEST_F(ServoTest, RevokeLatchesAndReacquisitionNeedsNewEpoch)
{
  ASSERT_TRUE(start());
  auto old = target(1, .4);
  ASSERT_EQ(e.submit(old, f, now), Acceptance::Accepted);
  e.requestStop(true);
  ASSERT_TRUE(step());
  EXPECT_FALSE(e.release(s.owner, s.epoch, f, now));
  EXPECT_EQ(e.status().command.positions, hold.positions);
  EXPECT_EQ(e.status().reason, Reason::Revoked);
  finish();
  EXPECT_FALSE(e.release(s.owner + 1, s.epoch, f, now));
  ASSERT_TRUE(e.release(s.owner, s.epoch, f, now));
  EXPECT_FALSE(start());
  ++s.epoch;
  ASSERT_TRUE(start());
  EXPECT_EQ(e.submit(old, f, now), Acceptance::Identity);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().phase, Phase::Ready);
  EXPECT_EQ(e.status().command.positions, hold.positions);
}

TEST_F(ServoTest, PermitStopsBeforeExpiry)
{
  s.valid_until_ns = now + 85 * ms;
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .3, 150 * ms), f, now), Acceptance::Accepted);
  for (int i = 0; i < 90; ++i) {
    ASSERT_TRUE(step());
    if (now >= s.valid_until_ns) {
      ASSERT_EQ(e.status().phase, Phase::Held);
    }
  }
  EXPECT_GT(e.status().command.positions[0], 0.);
  EXPECT_EQ(e.status().reason, Reason::Permit);
}
TEST_F(ServoTest, StopPathFitsPermissionBox)
{
  s.upper[0] = .0002;
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .5), f, now), Acceptance::Accepted);
  for (int i = 0; i < 150; ++i) {
    ASSERT_TRUE(step());
    ASSERT_LE(e.status().command.positions[0], s.upper[0]);
  }
  EXPECT_EQ(e.status().reason, Reason::Limit);
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_GT(e.status().command.positions[0], 0.);
}
TEST_F(ServoTest, FailedWriteCannotCommitOrRestart)
{
  ASSERT_TRUE(start());
  result = WriteResult::Unknown;
  ASSERT_EQ(e.submit(target(1, .1), f, now), Acceptance::Accepted);
  ASSERT_FALSE(step());
  EXPECT_EQ(e.status().phase, Phase::Fault);
  EXPECT_EQ(e.status().command.positions, hold.positions);
  EXPECT_EQ(e.status().first_written, 0U);
  EXPECT_FALSE(e.status().settled);
  result = WriteResult::Confirmed;
  EXPECT_FALSE(step());
  EXPECT_FALSE(start());
  EXPECT_EQ(writes, 1U);
}
TEST_F(ServoTest, LostFeedbackIsNotStandstill)
{
  ASSERT_TRUE(start());
  for (int i = 0; i < 10; ++i) ASSERT_TRUE(step(ms, false));
  EXPECT_FALSE(step(ms, false));
  EXPECT_EQ(e.status().reason, Reason::Feedback);
  EXPECT_FALSE(e.status().settled);
}
TEST_F(ServoTest, BackwardsTimeLatchesFault)
{
  ASSERT_TRUE(start());
  EXPECT_FALSE(e.tick(now - 1, f, writer, this));
  EXPECT_EQ(e.status().reason, Reason::Clock);
  EXPECT_EQ(writes, 0U);
}
TEST_F(ServoTest, AllocationFreeWatchdogBrake)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .15, 160 * ms), f, now), Acceptance::Accepted);
  allocations = 0;
  tracking = true;
  bool good = true;
  for (int i = 0; i < 350; ++i) good &= step();
  tracking = false;
  EXPECT_TRUE(good);
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_EQ(e.status().reason, Reason::Watchdog);
}
TEST_F(ServoTest, TargetReceivedAfterGapCannotReviveTheStream)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .3, 10 * ms), f, now), Acceptance::Accepted);
  for (int i = 0; i < 9; ++i) ASSERT_TRUE(step());
  auto t = target(2, -.3);
  t.source_ns += ms;
  ASSERT_EQ(e.submit(t, f, now + ms), Acceptance::Accepted);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().phase, Phase::Stopping);
  EXPECT_EQ(e.status().reason, Reason::TargetExpired);
  EXPECT_EQ(e.status().adopted, 1U);
  finish();
}
TEST_F(ServoTest, ValidOverlappingRenewalKeepsTracking)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .3, 10 * ms), f, now), Acceptance::Accepted);
  for (int i = 0; i < 9; ++i) ASSERT_TRUE(step());
  ASSERT_EQ(e.submit(target(2, -.3), f, now), Acceptance::Accepted);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().phase, Phase::Tracking);
  EXPECT_EQ(e.status().adopted, 2U);
}
TEST_F(ServoTest, NoInitialTargetDoesNotMoveAndLateFirstTargetCannotStart)
{
  ASSERT_TRUE(start());
  for (int i = 0; i < 99; ++i) ASSERT_TRUE(step());
  auto t = target(1, .3);
  t.source_ns += ms;
  ASSERT_EQ(e.submit(t, f, now + ms), Acceptance::Accepted);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_EQ(e.status().reason, Reason::Watchdog);
  EXPECT_EQ(e.status().command.positions, hold.positions);
}
TEST_F(ServoTest, ReversalNearLowerLimitUsesFullStoppingDistance)
{
  hold.positions[0] = -.97975;
  f.position = hold.positions;
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, -.5), f, now), Acceptance::Accepted);
  for (int i = 0; i < 160; ++i) {
    ASSERT_TRUE(step());
    ASSERT_GE(e.status().command.positions[0], s.lower[0]);
  }
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_EQ(e.status().reason, Reason::Limit);
}
TEST_F(ServoTest, DisplacementBudgetReservesBrakeEvenWhenTargetStillFresh)
{
  l.sample_travel[0] = .0001;
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .5, 150 * ms), f, now), Acceptance::Accepted);
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(step());
    ASSERT_LE(e.status().command.positions[0], l.sample_travel[0]);
  }
  EXPECT_EQ(e.status().phase, Phase::Held);
  EXPECT_EQ(e.status().reason, Reason::Limit);
}
TEST_F(ServoTest, RevokeWhileMovingBeatsPendingTarget)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .3), f, now), Acceptance::Accepted);
  for (int i = 0; i < 35; ++i) ASSERT_TRUE(step());
  ASSERT_EQ(e.submit(target(2, -.2), f, now), Acceptance::Accepted);
  e.requestStop(true);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().adopted, 1U);
  EXPECT_EQ(e.status().phase, Phase::Stopping);
  EXPECT_EQ(e.submit(target(3, .1), f, now), Acceptance::Inactive);
  finish();
  EXPECT_EQ(e.status().reason, Reason::Revoked);
}
TEST_F(ServoTest, RejectMissingJerkBadTakeoverAndOversizedPeriod)
{
  l.motion_jerk[2] = 0.;
  EXPECT_FALSE(start());
  l.motion_jerk[2] = 80.;
  f.position[12] += .02;
  EXPECT_FALSE(start());
  f.position = hold.positions;
  ASSERT_TRUE(start());
  EXPECT_FALSE(step(3 * ms));
  EXPECT_EQ(e.status().reason, Reason::Clock);
  EXPECT_EQ(writes, 0U);
}
TEST_F(ServoTest, StaleFeedbackFrameCannotBecomeNewMeasurement)
{
  ASSERT_TRUE(start());
  f.stamp_ns += ms;
  EXPECT_FALSE(step(ms, false));
  EXPECT_EQ(e.status().reason, Reason::Feedback);
}
TEST_F(ServoTest, NonParticipatingAxisTrackingLossFailsClosed)
{
  ASSERT_TRUE(start());
  f.position[14] += .11;
  EXPECT_FALSE(step(ms, false));
  EXPECT_EQ(e.status().reason, Reason::TrackingError);
  EXPECT_EQ(writes, 0U);
}
TEST_F(ServoTest, SevenAxesRepeatedReversalsStayContinuous)
{
  s.valid_until_ns = now + 15000 * ms;
  ASSERT_TRUE(start());
  for (Time i = 0; i < 10000; ++i) {
    if (i % 30 == 0) {
      auto t = target(i + 1, 0.);
      for (std::size_t j = 0; j < kArmAxes; ++j) {
        t.velocity[j] = .17 * std::sin(static_cast<double>(i) * .011 + static_cast<double>(j));
      }
      ASSERT_EQ(e.submit(t, f, now), Acceptance::Accepted);
    }
    const auto prior = e.status().command;
    ASSERT_TRUE(step());
    ASSERT_EQ(e.status().phase, Phase::Tracking) << i << " " << static_cast<int>(e.status().reason);
    const auto & x = e.status().command;
    for (std::size_t j = 0; j < kArmAxes; ++j) {
      ASSERT_LE(std::abs(x.accelerations[j] - prior.accelerations[j]), .08 + 1.e-11);
      ASSERT_LE(std::abs(x.velocities[j] - prior.velocities[j]), .004 + 1.e-11);
      ASSERT_LE(std::abs(x.positions[j] - prior.positions[j]), .001);
    }
  }
  e.requestStop();
  finish();
}

TEST_F(ServoTest, MissedDeadlineSurvivesLatestSnapshotOverwrite)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .2, 4 * ms), f, now), Acceptance::Accepted);
  for (int i = 0; i < 3; ++i) ASSERT_TRUE(step());
  auto t = target(2, -.1);
  t.source_ns += ms;
  ASSERT_EQ(e.submit(t, f, now + ms), Acceptance::Accepted);
  ++t.sequence;
  ++t.sample_id;
  ++t.source_ns;
  ASSERT_EQ(e.submit(t, f, now + ms + 1), Acceptance::Accepted);
  ASSERT_TRUE(step(ms + 1));
  ASSERT_EQ(e.status().reason, Reason::TargetExpired);
  EXPECT_EQ(e.status().adopted, 1U);
}

TEST_F(ServoTest, DelayedFeedbackCannotProveSettlingByWallTimeAlone)
{
  ASSERT_TRUE(start());
  e.requestStop();
  ASSERT_TRUE(step());
  for (int i = 0; i < 5; ++i) ASSERT_TRUE(step(ms, false));
  ++f.frame;
  f.stamp_ns += ms;
  ASSERT_TRUE(step(ms, false));
  EXPECT_FALSE(e.status().settled);
  EXPECT_FALSE(e.release(s.owner, s.epoch, f, now));
}

TEST_F(ServoTest, OldCalibrationPayloadModelAndSceneDoNotOverwriteTheLiveTarget)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .1), f, now), Acceptance::Accepted);
  ASSERT_TRUE(step());
  for (auto id : {&Target::model, &Target::calibration, &Target::payload, &Target::scene}) {
    auto t = target(2, -.1);
    ++(t.*id);
    EXPECT_EQ(e.submit(t, f, now), Acceptance::Identity);
  }
  EXPECT_EQ(e.received(), 1U);
  ASSERT_TRUE(step());
  EXPECT_EQ(e.status().adopted, 1U);
}

TEST_F(ServoTest, NoStandstillEvidenceBeforePermitEndLatchesFault)
{
  s.valid_until_ns = now + 20 * ms;
  ASSERT_TRUE(start());
  e.requestStop();
  for (int i = 0; i < 19; ++i) {
    ++f.frame;
    f.stamp_ns = now + ms;
    f.velocity[0] = .1;
    ASSERT_TRUE(step(ms, false));
    ASSERT_FALSE(e.status().settled);
  }
  EXPECT_FALSE(step());
  EXPECT_EQ(e.status().phase, Phase::Fault);
  EXPECT_EQ(e.status().reason, Reason::Permit);
}

// Isolate the handoff delay: the same 40 ms S-curve from rest to .032 rad/s
// (two 20 ms constant-jerk phases) is exactly representable by Rolling's cubics.
TEST_F(ServoTest, CompareConfirmedReplacementAndServoAcrossTwentyGridPhases)
{
  ASSERT_TRUE(start());
  ASSERT_EQ(e.submit(target(1, .032), f, now), Acceptance::Accepted);
  std::array<JointPoint, 41> reference{};
  for (std::size_t i = 1; i < reference.size(); ++i) {
    ASSERT_TRUE(step());
    reference[i] = e.status().command;
    ASSERT_EQ(e.status().phase, Phase::Tracking);
  }
  EXPECT_EQ(e.status().first_written, 1U);
  EXPECT_GT(reference[1].positions[0], 0.);
  EXPECT_NEAR(reference[40].velocities[0], .032, 1.e-12);
  constexpr double first = 80. * .02 * .02 * .02 / 6.;
  for (Time lead : {160U, 50U}) {
    for (Time phase = 0; phase < 20; ++phase) {
      RollingExecution roll;
      RollingBuffer buffer;
      const auto origin = now;
      ASSERT_TRUE(roll.configure({ms, 2 * ms, 4 * ms, 200 * ms, 2 * ms, l.stop}, l.motion));
      ASSERT_TRUE(roll.activate(hold, hold.positions, l.anchor_error));
      ASSERT_TRUE(buffer.configure({64, 600 * ms}, l.motion));
      ASSERT_TRUE(buffer.reset(hold));
      ASSERT_TRUE(roll.startSession(roll.sessionEpoch() + 1, 1, static_cast<std::int64_t>(origin)));
      auto publish = [&](Time from, Time arrival, bool final) {
        std::array<JointPoint, 21> points{};
        std::array<PointView, 21> views{};
        const std::size_t n = final ? 9 : 21;
        for (std::size_t i = 0; i < n; ++i) {
          auto & p = points[i];
          p = hold;
          p.time_ns = (from + 20 * i) * ms;
          if (final) {
            if (i == 1) {
              p.positions[0] = first;
              p.velocities[0] = .016;
            } else if (i >= 2 && i <= 6) {
              p.positions[0] = .00064 * static_cast<double>(i - 1);
              p.velocities[0] = .032;
            } else if (i == 7) {
              p.positions[0] = .00384 - first;
              p.velocities[0] = .016;
            } else if (i == 8)
              p.positions[0] = .00384;
          }
          views[i] = {p.time_ns, p.positions.data(), kAxisCount, p.velocities.data(), kAxisCount};
        }
        AdmissionContext ctx;
        ASSERT_TRUE(roll.readAdmissionContext(arrival, ctx));
        TrajectoryImage candidate;
        ASSERT_EQ(
          buffer.prepare({from * ms, views.data(), n, final}, ctx, candidate), RejectCode::kNone);
        ASSERT_EQ(buffer.commit(candidate, ctx), RejectCode::kNone);
        ASSERT_TRUE(roll.publishTrajectory(roll.sessionEpoch(), buffer.image(), arrival));
      };
      ASSERT_NO_FATAL_FAILURE(publish(0, origin, false));
      const Time at = 40 + phase;
      const Time splice = ((at + lead + 19) / 20) * 20;
      Time changed = 0;
      for (Time t = 0; t <= splice + 160; ++t) {
        const Time stamp = origin + t * ms;
        ASSERT_TRUE(roll.tick(static_cast<std::int64_t>(stamp), stamp, ms));
        roll.publishState(stamp);
        if (t == at) {
          ASSERT_NO_FATAL_FAILURE(publish(splice, stamp, true));
        }
        const auto & x = roll.desired();
        if (!changed && x.positions[0] != 0.) changed = t;
        if (t <= splice) {
          ASSERT_EQ(x.positions, hold.positions);
        } else if (t <= splice + 40) {
          const auto & expected = reference[t - splice];
          ASSERT_NEAR(x.positions[0], expected.positions[0], 1.e-12);
          ASSERT_NEAR(x.velocities[0], expected.velocities[0], 1.e-12);
          ASSERT_NEAR(x.accelerations[0], expected.accelerations[0], 1.e-10);
        }
      }
      ASSERT_EQ(changed, splice + 1);
      ASSERT_EQ(roll.stopReason(), StopReason::kCompleted);
      std::printf(
        "TIMING,%llu,%llu,%llu,%llu,%llu\n", static_cast<unsigned long long>(lead),
        static_cast<unsigned long long>(phase), static_cast<unsigned long long>(splice - at),
        static_cast<unsigned long long>(changed - at),
        static_cast<unsigned long long>(e.status().first_written));
    }
  }
}
}  // namespace
}  // namespace ctrl_rolling_trajectory::servo
