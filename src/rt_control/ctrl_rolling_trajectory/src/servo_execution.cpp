#include "servo_execution.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_rolling_trajectory::servo
{
namespace
{
bool positive(double x) noexcept
{
  return std::isfinite(x) && x > 0.;
}

bool inside(const Values & q, const DynamicEnvelope & box) noexcept
{
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    const auto & a = box.axes[i];
    if (
      !std::isfinite(q[i]) || q[i] < a.position_lower + a.position_margin_lower ||
      q[i] > a.position_upper - a.position_margin_upper)
      return false;
  }
  return true;
}
}  // namespace

bool ServoExecution::configure(const Limits & p) noexcept
{
  if (status_.phase != Phase::Idle) return false;
  configured_ = false;
  StopTrajectory test;
  if (
    !test.configure(p.motion, p.stop) || !p.min_period_ns || p.max_period_ns < p.min_period_ns ||
    !p.max_feedback_age_ns || !p.max_feedback_gap_ns || !p.max_source_age_ns || !p.watchdog_ns ||
    !p.settle_ns)
    return false;
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    const auto & a = p.motion.axes[i];
    if (
      !positive(p.tracking_error[i]) || !positive(p.anchor_error[i]) ||
      !positive(p.settled_velocity[i]) || p.stop.lift[i] != (i == kAxisCount - 1U))
      return false;
    if (
      i < kBothAxes &&
      (!positive(p.motion_jerk[i]) || !positive(p.sample_travel[i]) ||
       p.stop.deceleration[i] < std::max(a.acceleration_positive, a.acceleration_negative))) {
      return false;
    }
  }
  limits_ = p;
  configured_ = true;
  return true;
}

bool ServoExecution::matches(
  const Values & a, const Values & b, const Values & tolerance) const noexcept
{
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    if (!std::isfinite(a[i]) || !std::isfinite(b[i]) || std::abs(a[i] - b[i]) > tolerance[i])
      return false;
  }
  return true;
}

bool ServoExecution::fresh(const Feedback & f, Time now) const noexcept
{
  return f.frame && f.stamp_ns && f.stamp_ns <= now &&
         now - f.stamp_ns <= limits_.max_feedback_age_ns && inside(f.position, limits_.motion) &&
         std::all_of(
           f.velocity.begin(), f.velocity.end(), [](double x) { return std::isfinite(x); });
}

bool ServoExecution::stationary(const Feedback & f) const noexcept
{
  return matches(f.velocity, Values{}, limits_.settled_velocity);
}

bool ServoExecution::acquire(
  const Session & s, const JointPoint & hold, const Feedback * window, std::size_t count,
  Time now) noexcept
{
  if (!window || count < 2U) return false;
  const auto & current = window[count - 1U];
  if (
    !configured_ || status_.phase != Phase::Idle || !s.owner || !s.id || !s.permit || !s.model ||
    !s.calibration || !s.payload || !s.scene || s.epoch <= session_.epoch ||
    s.valid_until_ns <= now || s.valid_until_ns - now <= limits_.settle_ns ||
    s.valid_until_ns - now - limits_.settle_ns <= limits_.max_period_ns || !fresh(current, now) ||
    current.stamp_ns <= window[0].stamp_ns ||
    current.stamp_ns - window[0].stamp_ns < limits_.settle_ns || hold.velocities != Values{} ||
    hold.accelerations != Values{})
    return false;
  auto region = limits_.motion;
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    auto & a = region.axes[i];
    if (!std::isfinite(s.lower[i]) || !std::isfinite(s.upper[i])) return false;
    a.position_lower = std::max(s.lower[i], a.position_lower + a.position_margin_lower);
    a.position_upper = std::min(s.upper[i], a.position_upper - a.position_margin_upper);
    a.position_margin_lower = a.position_margin_upper = 0.;
  }
  StopTrajectory brake;
  if (!inside(hold.positions, region) || !brake.configure(region, limits_.stop)) return false;
  for (std::size_t i = 0; i < count; ++i) {
    const auto & sample = window[i];
    if (
      !sample.frame || !sample.stamp_ns || !inside(sample.position, region) ||
      !stationary(sample) || !matches(hold.positions, sample.position, limits_.anchor_error))
      return false;
    if (i > 0U) {
      const auto & prev = window[i - 1U];
      if (
        sample.frame - 1U != prev.frame || sample.stamp_ns <= prev.stamp_ns ||
        sample.stamp_ns - prev.stamp_ns > limits_.max_feedback_gap_ns)
        return false;
    }
  }
  if (s.group != Group::Right && s.group != Group::Left && s.group != Group::IndependentBoxes)
    return false;
  Time deadline = s.valid_until_ns;
  if (s.group == Group::IndependentBoxes) {
    if (!limits_.max_pair_skew_ns || s.hold_timeout_ns <= limits_.settle_ns) return false;
    for (const auto & b : s.bindings) {
      if (!b.session || !b.calibration || !b.permit || b.permit_end_ns <= now) return false;
      deadline = std::min(deadline, b.permit_end_ns);
    }
    if (
      deadline - now <= limits_.settle_ns ||
      deadline - now - limits_.settle_ns <= limits_.max_period_ns)
      return false;
  }
  session_ = s;
  session_.valid_until_ns = deadline;
  last_pair_ = {};
  pause_ = brake;
  pausing_ = false;
  pause_elapsed_ = hold_id_ = pause_held_since_ = stable_since_ = 0;
  confirmed_ns_.store(0);
  hold_request_.store(Side::None);
  region_ = region;
  brake_ = brake;
  status_ = {};
  status_.phase = Phase::Ready;
  status_.command = hold;
  status_.command.time_ns = 0;
  active_ = {};
  (void)targets_.acquire();
  acquired_ns_ = last_tick_ = now;
  last_frame_ = current.frame;
  last_stamp_ = current.stamp_ns;
  stop_elapsed_ = settled_since_ = settled_frame_ = source_floor_ = sample_floor_ = receive_floor_ =
    0;
  held_since_ = source_deadline_ = 0;
  gap_ = Reason::None;
  stop_request_.store(0);
  received_.store(0);
  accepting_.store(true, std::memory_order_release);
  return true;
}

bool ServoExecution::release(Time owner, Time epoch, const Feedback & f, Time now) noexcept
{
  if (
    status_.phase != Phase::Held || !status_.settled || owner != session_.owner ||
    epoch != session_.epoch || now < last_tick_ || now - last_tick_ > limits_.max_period_ns ||
    !fresh(f, now) || f.frame != last_frame_ || f.stamp_ns != last_stamp_ || !stationary(f) ||
    !matches(f.position, status_.command.positions, limits_.anchor_error))
    return false;
  status_.phase = Phase::Idle;
  status_.settled = false;
  return true;
}

Acceptance ServoExecution::validatePair(Target & t, Time now) const noexcept
{
  const auto side = hold_request_.load(std::memory_order_acquire);
  const Time confirmed = confirmed_ns_.load(std::memory_order_acquire);
  const auto right = t.sources[0].stamp_ns, left = t.sources[1].stamp_ns;
  if (std::max(right, left) - std::min(right, left) > limits_.max_pair_skew_ns)
    return Acceptance::Invalid;
  const bool waiting = side != Side::None && (!confirmed || std::min(right, left) <= confirmed);
  if (t.hold_id != hold_id_) return Acceptance::Identity;
  for (std::size_t i = 0; i < 2; ++i) {
    const auto & b = session_.bindings[i];
    const auto & frame = t.sources[i];
    const bool held = side == (i == 0 ? Side::Right : Side::Left);
    if (
      frame.session != b.session || frame.calibration != b.calibration ||
      frame.permit != b.permit || frame.stage != (held ? Stage::Holding : Stage::Tracking))
      return Acceptance::Identity;
    if (frame.sequence <= last_pair_[i].sequence || frame.stamp_ns <= last_pair_[i].stamp_ns)
      return Acceptance::Stale;
    if (
      frame.stamp_ns > t.source_ns || frame.valid_until_ns <= now ||
      frame.valid_until_ns - frame.stamp_ns > limits_.max_source_age_ns)
      return Acceptance::Expired;
    t.valid_until_ns = std::min(t.valid_until_ns, frame.valid_until_ns);
    if (held || waiting) {
      for (std::size_t j = i * kArmAxes; j < (i + 1) * kArmAxes; ++j)
        if (t.velocity[j] != 0.) return Acceptance::Invalid;
    }
  }
  return Acceptance::Accepted;
}

Acceptance ServoExecution::submit(const Target & input, const Feedback & f, Time now) noexcept
{
  Target t = input;
  if (!accepting_.load(std::memory_order_acquire) || stop_request_.load())
    return Acceptance::Inactive;
  if (
    t.owner != session_.owner || t.epoch != session_.epoch || t.session != session_.id ||
    t.permit != session_.permit || t.model != session_.model ||
    t.calibration != session_.calibration || t.payload != session_.payload ||
    t.scene != session_.scene)
    return Acceptance::Identity;
  if (
    t.sequence <= received_.load() || t.sample_id <= sample_floor_ ||
    t.source_ns <= source_floor_ || now < receive_floor_ || t.source_ns < acquired_ns_)
    return Acceptance::Stale;
  if (
    t.source_ns > now || t.valid_until_ns <= now || now >= session_.valid_until_ns ||
    t.valid_until_ns - t.source_ns > limits_.max_source_age_ns)
    return Acceptance::Expired;
  if (
    !fresh(f, now) || f.frame != t.feedback_frame ||
    !matches(f.position, t.measured_anchor, limits_.anchor_error))
    return Acceptance::Anchor;
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    double v = t.velocity[i];
    if (!std::isfinite(v) || (!participates(session_.group, i) && v != 0.))
      return Acceptance::Invalid;
    if (v > region_.axes[i].velocity_positive || v < -region_.axes[i].velocity_negative)
      return Acceptance::Speed;
  }
  if (session_.group == Group::IndependentBoxes) {
    const auto verdict = validatePair(t, now);
    if (verdict != Acceptance::Accepted) return verdict;
    last_pair_ = t.sources;
  } else {
    // A malformed paired frame must never fall through to a single arm.
    if (t.hold_id) return Acceptance::Invalid;
    for (const auto & source : t.sources) {
      if (
        source.session || source.calibration || source.permit || source.sequence ||
        source.stamp_ns || source.valid_until_ns || source.stage != Stage::Tracking)
        return Acceptance::Invalid;
    }
  }
  // A later valid sample may overwrite the first late sample before RT reads it.
  // Carry the gap until the owner explicitly starts a new epoch.
  if (gap_ == Reason::None) {
    if (source_deadline_ && now >= source_deadline_)
      gap_ = Reason::TargetExpired;
    else if (now - (receive_floor_ ? receive_floor_ : acquired_ns_) >= limits_.watchdog_ns)
      gap_ = Reason::Watchdog;
  }
  source_deadline_ = t.valid_until_ns;
  targets_.writingSlot() = {t, now, gap_};
  source_floor_ = t.source_ns;
  sample_floor_ = t.sample_id;
  receive_floor_ = now;
  received_.store(t.sequence, std::memory_order_release);
  targets_.publish();
  return Acceptance::Accepted;
}

bool ServoExecution::requestHold(Side side, Time id) noexcept
{
  if (
    session_.group != Group::IndependentBoxes || (side != Side::Left && side != Side::Right) ||
    !id || hold_id_ || !accepting_.load() || stop_request_.load())
    return false;
  hold_id_ = id;
  hold_request_.store(side, std::memory_order_release);
  return true;
}

Reason ServoExecution::track(Time dt, JointPoint & next) noexcept
{
  const auto request = hold_request_.load(std::memory_order_acquire);
  if (request == Side::None) return advance(active_.target.velocity, dt, next);
  auto & hold = status_.hold;
  if (hold.side == Side::None) {
    // Plan only the requested arm. Its stop duration must not depend on the peer.
    auto start = status_.command;
    for (std::size_t i = 0; i < kBothAxes; ++i) {
      if ((i < kArmAxes) != (request == Side::Right))
        start.velocities[i] = start.accelerations[i] = 0.;
    }
    if (!pause_.begin(start)) return Reason::Solver;
    hold.side = request;
    hold.request_id = hold_id_;
    pausing_ = true;
  }
  if (
    hold.measured_stopped && active_.target.hold_id == hold.request_id &&
    active_.target.sources[0].stamp_ns > hold.confirmed_ns &&
    active_.target.sources[1].stamp_ns > hold.confirmed_ns)
    pausing_ = false;
  // The peer tracks zero while waiting. Validate one combined reference and
  // its group stop before writing, including every tick of a unilateral brake.
  return advance(pausing_ ? Values{} : active_.target.velocity, dt, next);
}

bool ServoExecution::holdStable(const Feedback & f) const noexcept
{
  const auto begin = status_.hold.side == Side::Right ? 0U : kArmAxes;
  for (std::size_t i = begin; i < begin + kArmAxes; ++i) {
    if (
      std::abs(f.velocity[i]) > limits_.settled_velocity[i] ||
      std::abs(f.position[i] - status_.command.positions[i]) > limits_.anchor_error[i])
      return false;
  }
  return true;
}

void ServoExecution::observeHold(const Feedback & f, Time now) noexcept
{
  auto & hold = status_.hold;
  if (pause_.state() != StopTrajectoryState::kHolding) return;
  hold.command_held = true;
  if (!pause_held_since_) pause_held_since_ = now;
  if (hold.measured_stopped) return;
  if (f.stamp_ns <= pause_held_since_ || !holdStable(f)) {
    stable_since_ = 0;
    return;
  }
  if (!stable_since_) stable_since_ = f.stamp_ns;
  if (f.stamp_ns - stable_since_ >= limits_.settle_ns) {
    hold.measured_stopped = true;
    hold.confirmed_ns = now;
    confirmed_ns_.store(now, std::memory_order_release);
  }
}

void ServoExecution::requestStop(bool revoke) noexcept
{
  stop_request_.fetch_or(revoke ? 2U : 1U, std::memory_order_release);
}

Reason ServoExecution::advance(const Values & velocity, Time dt, JointPoint & next) noexcept
{
  next = status_.command;
  next.time_ns += dt;
  auto box = region_;
  bool limited = pausing_;
  JointPoint braking;
  if (
    pausing_ && (dt > std::numeric_limits<Time>::max() - pause_elapsed_ ||
                 !pause_.sample(pause_elapsed_ + dt, braking)))
    return Reason::Solver;
  for (std::size_t i = 0; i < kBothAxes; ++i) {
    if (!participates(session_.group, i)) continue;
    auto & axis = box.axes[i];
    axis.position_lower =
      std::max(axis.position_lower, sample_origin_[i] - limits_.sample_travel[i]);
    axis.position_upper =
      std::min(axis.position_upper, sample_origin_[i] + limits_.sample_travel[i]);
    double & q = next.positions[i];
    double & v = next.velocities[i];
    double & a = next.accelerations[i];
    if (pausing_ && (i < kArmAxes) == (status_.hold.side == Side::Right)) {
      q = braking.positions[i];
      v = braking.velocities[i];
      a = braking.accelerations[i];
      continue;
    }
    StopProfile curve;
    // Braking in the target velocity frame produces a jerk-limited velocity transition.
    const double jerk = limits_.motion_jerk[i];
    const double error = v - velocity[i];
    if (error + a * std::abs(a) / (2. * jerk) == 0.) {
      // The last jerk ramp alone reaches the target. Avoid a negative sub-ulp
      // duration from subtracting two equal accelerations at this boundary.
      curve = {std::copysign(1., a), -jerk, 0., std::abs(a) / jerk, 0., 0., jerk};
    } else if (!minimumTime(
                 error, a, std::min(axis.acceleration_positive, axis.acceleration_negative), jerk,
                 curve)) {
      return Reason::Solver;
    }
    const double durations[] = {curve.t1, curve.t2, curve.t3};
    const double jerks[] = {curve.sigma * curve.jerk1, 0., curve.sigma * curve.jerk};
    double remaining = static_cast<double>(dt) * 1.e-9;
    for (std::size_t j = 0; j < 3 && remaining > 0.; ++j) {
      const double h = std::min(remaining, durations[j]);
      if (h == 0.) continue;
      const double a1 = a + jerks[j] * h;
      const double v1 = v + (a + a1) * h * .5;
      const double q1 = q + v * h + (2. * a + a1) * h * h / 6.;
      // Bernstein controls bound the whole interval, including reversals within a tick.
      const double vm = v + a * h * .5;
      if (!std::isfinite(q1) || !std::isfinite(v1) || !std::isfinite(a1) || !std::isfinite(vm))
        return Reason::Solver;
      if (
        std::min({q, q + v * h / 3., q1 - v1 * h / 3., q1}) < axis.position_lower ||
        std::max({q, q + v * h / 3., q1 - v1 * h / 3., q1}) > axis.position_upper ||
        std::min({v, vm, v1}) < -axis.velocity_negative ||
        std::max({v, vm, v1}) > axis.velocity_positive || a1 < -axis.acceleration_negative ||
        a1 > axis.acceleration_positive)
        return Reason::Limit;
      q = q1;
      v = v1;
      a = a1;
      remaining -= h;
    }
    if (curve.duration() <= static_cast<double>(dt) * 1.e-9) {
      v = velocity[i];
      a = 0.;
      q += v * remaining;
    } else {
      limited = true;
    }
  }
  if (!inside(next.positions, box)) return Reason::Limit;
  StopTrajectory preview;
  if (!preview.configure(box, limits_.stop)) return Reason::Permit;
  if (!preview.begin(next)) return Reason::Limit;
  const Time available = session_.valid_until_ns - last_tick_;
  if (
    available <= limits_.max_period_ns || available - limits_.max_period_ns <= limits_.settle_ns ||
    preview.durationNs() >= available - limits_.max_period_ns - limits_.settle_ns)
    return Reason::Permit;
  status_.limited = limited;
  return Reason::None;
}

bool ServoExecution::fault(Reason reason) noexcept
{
  accepting_.store(false, std::memory_order_release);
  status_.phase = Phase::Fault;
  status_.hold.measured_stopped = false;
  status_.reason = reason;
  status_.settled = false;
  return false;
}

void ServoExecution::stop(Reason reason) noexcept
{
  accepting_.store(false, std::memory_order_release);
  status_.reason = reason;
  status_.hold.measured_stopped = false;
  confirmed_ns_.store(0);
  status_.limited = false;
  pausing_ = false;
  if (!brake_.begin(status_.command)) {
    fault(Reason::Solver);
    return;
  }
  status_.phase = brake_.state() == StopTrajectoryState::kHolding ? Phase::Held : Phase::Stopping;
}

void ServoExecution::settle(const Feedback & f) noexcept
{
  if (
    f.stamp_ns <= held_since_ || !stationary(f) ||
    !matches(f.position, status_.command.positions, limits_.anchor_error)) {
    settled_since_ = settled_frame_ = 0;
    status_.settled = false;
    return;
  }
  if (f.frame == settled_frame_) return;
  settled_frame_ = f.frame;
  if (!settled_since_) settled_since_ = f.stamp_ns;
  status_.settled = f.stamp_ns - settled_since_ >= limits_.settle_ns;
}

bool ServoExecution::tick(
  Time now, const Feedback & f, Writer write, void * context, bool confirm_anchor) noexcept
{
  if (status_.phase == Phase::Idle || status_.phase == Phase::Fault) return false;
  if (
    now <= last_tick_ || now - last_tick_ < limits_.min_period_ns ||
    now - last_tick_ > limits_.max_period_ns)
    return fault(Reason::Clock);
  const Time dt = now - last_tick_;
  last_tick_ = now;
  ++status_.cycle;
  if (
    !fresh(f, now) || f.frame < last_frame_ || f.stamp_ns < last_stamp_ ||
    (f.frame == last_frame_) != (f.stamp_ns == last_stamp_))
    return fault(Reason::Feedback);
  if (
    f.frame != last_frame_ &&
    (f.frame - 1U != last_frame_ || f.stamp_ns - last_stamp_ > limits_.max_feedback_gap_ns)) {
    status_.settled = false;
    settled_since_ = settled_frame_ = stable_since_ = 0;
    if (status_.hold.measured_stopped) stop(Reason::HoldLost);
  }
  last_frame_ = f.frame;
  last_stamp_ = f.stamp_ns;
  if (
    !inside(f.position, region_) ||
    !matches(f.position, status_.command.positions, limits_.tracking_error))
    return fault(Reason::TrackingError);
  if (!status_.settled && now >= session_.valid_until_ns) return fault(Reason::Permit);
  if (status_.hold.measured_stopped && !holdStable(f)) stop(Reason::HoldLost);
  if (
    pausing_ && pause_held_since_ && !status_.hold.measured_stopped &&
    now - pause_held_since_ >= session_.hold_timeout_ns)
    stop(Reason::HoldTimeout);
  const bool holding_before_tick = status_.phase == Phase::Held;
  JointPoint next = status_.command;
  next.time_ns += dt;
  Time used = 0;
  if (status_.phase == Phase::Ready || status_.phase == Phase::Tracking) {
    const auto request = stop_request_.load(std::memory_order_acquire);
    if (request) {
      stop((request & 2U) ? Reason::Revoked : Reason::Operator);
    } else if (confirm_anchor && status_.cycle == 1U) {
      // The shared writer records an actual stationary first sample at P.
    } else if (const auto * incoming = targets_.acquire()) {
      if (incoming->received_ns > now) return fault(Reason::Clock);
      if (incoming->gap != Reason::None) {
        stop(incoming->gap);
      } else if (now >= incoming->target.valid_until_ns) {
        stop(Reason::TargetExpired);
      } else if (now - incoming->received_ns >= limits_.watchdog_ns) {
        stop(Reason::Watchdog);
      } else if (
        incoming->target.feedback_frame > f.frame ||
        !matches(incoming->target.measured_anchor, f.position, limits_.anchor_error)) {
        stop(Reason::TrackingError);
      } else {
        active_ = *incoming;
        sample_origin_ = status_.command.positions;
        status_.phase = Phase::Tracking;
        status_.adopted = active_.target.sequence;
        status_.adopted_sources = active_.target.sources;
        status_.first_written = 0;
      }
    }
    if (status_.phase == Phase::Ready && now - acquired_ns_ >= limits_.watchdog_ns)
      stop(Reason::Watchdog);
    if (status_.phase == Phase::Tracking) {
      status_.source_age_ns =
        now - (session_.group == Group::IndependentBoxes
                 ? std::min(active_.target.sources[0].stamp_ns, active_.target.sources[1].stamp_ns)
                 : active_.target.source_ns);
      if (now >= active_.target.valid_until_ns)
        stop(Reason::TargetExpired);
      else if (now - active_.received_ns >= limits_.watchdog_ns)
        stop(Reason::Watchdog);
      else {
        const auto why = track(dt, next);
        const auto pending = stop_request_.load(std::memory_order_acquire);
        if (pending)
          stop((pending & 2U) ? Reason::Revoked : Reason::Operator);
        else if (why != Reason::None)
          stop(why);
        else if (!pausing_)
          used = status_.adopted;
      }
    }
  }
  if (status_.phase == Phase::Fault) return false;
  bool stopped = false;
  if (status_.phase == Phase::Stopping) {
    if (
      dt > std::numeric_limits<Time>::max() - stop_elapsed_ ||
      !brake_.sample(stop_elapsed_ + dt, next))
      return fault(Reason::Solver);
    stopped = brake_.state() == StopTrajectoryState::kHolding;
  } else if (status_.phase == Phase::Held) {
    next = status_.command;
    next.time_ns += dt;
  }
  if (!inside(next.positions, region_)) return fault(Reason::Limit);
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    const auto & a = region_.axes[i];
    if (
      !std::isfinite(next.velocities[i]) || !std::isfinite(next.accelerations[i]) ||
      next.velocities[i] > a.velocity_positive || next.velocities[i] < -a.velocity_negative)
      return fault(Reason::Limit);
  }
  if (!write || write(context, status_.cycle, next) != WriteResult::Confirmed)
    return fault(Reason::WriteFailure);
  status_.command = next;
  if (pausing_) {
    pause_elapsed_ += dt;
    observeHold(f, now);
  }
  if (used) {
    status_.written_sequence = used;
    if (!status_.first_written) status_.first_written = status_.cycle;
  }
  if (status_.phase == Phase::Stopping) {
    stop_elapsed_ += dt;
    if (stopped) status_.phase = Phase::Held;
  }
  if (status_.phase == Phase::Held) {
    if (!holding_before_tick) held_since_ = now;
    settle(f);
    if (!status_.settled && now >= session_.valid_until_ns) return fault(Reason::Permit);
  }
  return true;
}
}  // namespace ctrl_rolling_trajectory::servo
