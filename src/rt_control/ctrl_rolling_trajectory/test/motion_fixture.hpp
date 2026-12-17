#pragma once
#include "rolling_test_joints.hpp"
#include "servo_allocations.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <thread>
#include "motion_controller.hpp"

namespace ctrl_rolling_trajectory::servo
{
constexpr Time ms = 1'000'000;
struct Rig
{
  Config cfg;
  MotionController control;
  Key key{1, 2, 3, 4};
  Time now = 1000 * ms, count{}, permit_end{now + 10000 * ms};
  JointPoint hold;
  std::array<Feedback, 5> feedback{};
  WriteResult result = WriteResult::Confirmed;
  static WriteResult writer(void * context, Time, const JointPoint &) noexcept
  {
    auto & r = *static_cast<Rig *>(context);
    ++r.count;
    return r.result;
  }
  Rig()
  {
    cfg.output = Output::Mock;
    cfg.buffer.capacity = 64;
    cfg.buffer.max_horizon_ns = 600 * ms;
    cfg.buffer.splice_position_tolerance.fill(1e-9);
    cfg.buffer.splice_velocity_tolerance.fill(1e-9);
    cfg.joints = kTestJointNames;
    auto & l = cfg.limits;
    for (auto & a : l.motion.axes) a = {-1, 1, 1, 1, 4, 4, 4, 4, .01, .01};
    l.stop.deceleration.fill(4);
    l.stop.jerk.fill(160);
    l.stop.lift.back() = true;
    l.motion_jerk.fill(80);
    l.sample_travel.fill(.1);
    l.anchor_error.fill(.001);
    l.tracking_error.fill(.04);
    l.settled_velocity.fill(.0001);
    l.min_period_ns = ms / 2;
    l.max_period_ns = 2 * ms;
    l.max_feedback_gap_ns = 2 * ms;
    l.max_source_age_ns = 200 * ms;
    l.max_feedback_age_ns = 10 * ms;
    l.settle_ns = 4 * ms;
    l.watchdog_ns = 100 * ms;
    cfg.trace_capacity = 1200;
    cfg.settle_timeout_ns = 50 * ms;
    cfg.rolling = {ms, 2 * ms, 4 * ms, 200 * ms, 2 * ms, l.stop};
    hold.positions[7] = .1;
    hold.positions[14] = -.25;
    for (std::size_t i = 0; i < 5; ++i)
      feedback[i] = {i + 1, now - (4 - i) * ms, hold.positions, {}};
  }
  bool init() { return control.configure(cfg, hold, key.epoch, writer, this); }
  ServoInput target(Time seq = 1, double v = .1, bool retain = false) const
  {
    ServoInput in;
    in.key = key;
    in.retain_task = retain;
    in.permission = {key.owner, key.epoch, key.epoch, 5, 6, 7, 8, 9, permit_end, {}, {}};
    in.permission.lower.fill(-.98);
    in.permission.upper.fill(.98);
    in.target = {
      key.owner,
      key.epoch,
      key.epoch,
      9,
      seq,
      seq,
      now,
      now + 80 * ms,
      feedback.back().frame,
      {},
      feedback.back().position,
      5,
      6,
      7,
      8};
    in.target.velocity[0] = v;
    std::copy_n(cfg.joints.begin(), 7, in.names.begin());
    return in;
  }
  RollingInput batch() const
  {
    RollingInput b{key, 1, now + 10 * ms, {hold, hold}, true};
    b.points.back().time_ns = 100 * ms;
    b.points.back().positions[0] += .002;
    return b;
  }
  Result servo(const ServoInput & x) { return control.servo(x, feedback.data(), 5, now); }
  Result roll(const RollingInput & x) { return control.rolling(x, feedback.data(), 5, now); }
  bool step(bool moving = false, Time dt = ms)
  {
    auto q = control.state().command;
    now += dt;
    const auto frame = feedback.back().frame + 1;
    std::rotate(feedback.begin(), feedback.begin() + 1, feedback.end());
    feedback.back() = {frame, now, q.positions, q.velocities};
    if (moving) feedback.back().velocity[2] = .03;
    const auto before = count;
    servo_test::tracking = true;
    const bool ok = control.update(now, feedback.back());
    servo_test::tracking = false;
    EXPECT_LE(count - before, 1U);
    return ok;
  }
  void run(int steps, bool moving = false)
  {
    for (int i = 0; i < steps; ++i) ASSERT_TRUE(step(moving)) << i;
  }
};
}  // namespace ctrl_rolling_trajectory::servo
