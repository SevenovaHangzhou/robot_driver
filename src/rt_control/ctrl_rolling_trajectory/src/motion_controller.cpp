#include "motion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_rolling_trajectory::servo
{
namespace
{
bool near(const Values & x, const Values & y, const Values & tolerance) noexcept
{
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i]) || std::abs(x[i] - y[i]) > tolerance[i])
      return false;
  }
  return true;
}
bool validFeedback(const Feedback & f, Time now, const Limits & limits) noexcept
{
  if (!f.frame || !f.stamp_ns || now < f.stamp_ns || now - f.stamp_ns > limits.max_feedback_age_ns)
    return false;
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    const auto & a = limits.motion.axes[i];
    if (
      !std::isfinite(f.position[i]) || !std::isfinite(f.velocity[i]) ||
      f.position[i] < a.position_lower + a.position_margin_lower ||
      f.position[i] > a.position_upper - a.position_margin_upper)
      return false;
  }
  return true;
}
}  // namespace

struct MotionController::Run
{
  ServoExecution servo;
  RollingExecution rolling;
  RollingBuffer buffer;
  Session binding{};
  Side requested_side{Side::None};
  Time hold_id{};
  State rt{};
  LatestSnapshotExchange<State> reports;
  std::atomic<bool> done{false}, closing{false};
  std::atomic<Stop> requested{Stop::None};
  Time request_id{};  // Serialized ingress owns the receipt.
  std::atomic<Time> received{0};
  Time origin{}, last_tick{}, last_frame{}, last_stamp{}, held_since{}, settled_since{};
  Time start{};
  std::vector<Sample> samples;
  MotionController * controller{};
  const Feedback * feedback{};
  Time current{};
};

MotionController::MotionController() = default;
MotionController::~MotionController() = default;

bool MotionController::configure(
  const Config & c, const JointPoint & hold, Time epoch, Writer writer, void * context)
{
  if (
    (run_ && !failed_) || external_.owner || !epoch || epoch <= epoch_ ||
    epoch == std::numeric_limits<Time>::max() || c.trace_capacity < 3 ||
    c.settle_timeout_ns <= c.limits.settle_ns || (c.output == Output::Mock && !writer) ||
    (c.output != Output::Mock && c.output != Output::Shadow && c.output != Output::Disabled))
    return false;
  static_assert(std::atomic<Run *>::is_always_lock_free);
  static_assert(std::atomic<Stop>::is_always_lock_free);
  // Protocol order comes from the configured 15-axis controller.
  JointNames parsed;
  std::string error;
  if (
    !parseJointNames({c.joints.begin(), c.joints.end()}, parsed, error) ||
    hold.velocities != Values{} || hold.accelerations != Values{})
    return false;
  ServoExecution check;
  RollingExecution roll;
  RollingBuffer buf;
  if (
    !check.configure(c.limits) || !roll.configure(c.rolling, c.limits.motion) ||
    !roll.desiredIsValid(hold) || !buf.configure(c.buffer, c.limits.motion) ||
    c.rolling.stop_envelope.jerk != c.limits.stop.jerk ||
    c.rolling.stop_envelope.deceleration != c.limits.stop.deceleration ||
    c.rolling.stop_envelope.lift != c.limits.stop.lift)
    return false;
  // Upper bound for minimumTime: three acceleration ramps plus the longest
  // constant-deceleration phase. Group synchronization uses the longest arm.
  long double reserve = 0.;
  for (std::size_t i = 0; i < kBothAxes; ++i) {
    const auto & axis = c.limits.motion.axes[i];
    const long double a = c.limits.stop.deceleration[i], j = c.limits.stop.jerk[i];
    const long double v = std::max(axis.velocity_positive, axis.velocity_negative);
    reserve = std::max(reserve, (v / a + 3.5L * a / j) * 1.e9L / c.limits.min_period_ns);
  }
  if (!std::isfinite(reserve) || std::ceil(reserve) + 3 > c.trace_capacity) return false;
  brake_reserve_ = static_cast<std::size_t>(std::ceil(reserve)) + 1U;
  pending_.store(nullptr);
  active_ = nullptr;
  run_.reset();
  cfg_ = c;
  hold_ = hold;
  epoch_ = epoch;
  writer_ = c.output == Output::Mock ? writer : nullptr;
  context_ = context;
  completed_.reset();
  latest_ = {};
  latest_.command = hold;
  latest_.shadow = c.output == Output::Shadow;
  failed_ = false;
  return true;
}

bool MotionController::validKey(const Key & k) noexcept
{
  return k.owner && k.source && k.task && k.epoch;
}

bool MotionController::stationary(
  const JointPoint & anchor, const Feedback * f, std::size_t n, Time now) const noexcept
{
  if (
    !f || n < 2 || anchor.velocities != Values{} || anchor.accelerations != Values{} ||
    !validFeedback(f[n - 1], now, cfg_.limits))
    return false;
  for (std::size_t i = 0; i < n; ++i) {
    if (
      !validFeedback(f[i], f[i].stamp_ns, cfg_.limits) ||
      !near(f[i].velocity, {}, cfg_.limits.settled_velocity) ||
      !near(f[i].position, anchor.positions, cfg_.limits.anchor_error))
      return false;
    if (
      i && (f[i].frame - 1 != f[i - 1].frame || f[i].stamp_ns <= f[i - 1].stamp_ns ||
            f[i].stamp_ns - f[i - 1].stamp_ns > cfg_.limits.max_feedback_gap_ns))
      return false;
  }
  return f[n - 1].stamp_ns - f[0].stamp_ns >= cfg_.limits.settle_ns;
}

Result MotionController::gate(Mode m, const Key & k) const noexcept
{
  if (cfg_.output == Output::Disabled) return Result::Disabled;
  if (failed_ || epoch_ == std::numeric_limits<Time>::max()) return Result::Fault;
  if (!validKey(k)) return Result::Invalid;
  if (k.epoch != epoch_) return Result::WrongEpoch;
  if (external_.owner) return Result::Busy;
  if (!run_) return Result::Accepted;
  if (latest_.mode != m) return Result::Busy;
  if (!(latest_.key == k)) return Result::WrongOwner;
  if (run_->closing.load() || run_->requested.load() != Stop::None || run_->done.load())
    return Result::Stopping;
  return Result::Accepted;
}

void MotionController::claim(std::unique_ptr<Run> run)
{
  run->controller = this;
  run->rt.received = run->received.load();
  latest_ = run->rt;
  run_ = std::move(run);
  pending_.store(run_.get(), std::memory_order_release);
}

void MotionController::retire()
{
  hold_ = latest_.command;
  hold_.velocities.fill(0.);
  hold_.accelerations.fill(0.);
  hold_.time_ns = 0;
  completed_ = std::move(run_);
  ++epoch_;
  latest_.mode = Mode::Free;
  latest_.retained = false;
}

void MotionController::collect()
{
  if (!run_) return;
  // done is the RT owner's last access. Only then can ingress reclaim the run.
  const bool done = run_->done.load(std::memory_order_acquire);
  if (done)
    latest_ = run_->rt;
  else if (const auto * report = run_->reports.acquire())
    latest_ = *report;
  latest_.received = run_->received.load();
  // Pair the request and its ID under the ingress lock. A revoke can arrive
  // during a finish brake, even after the last execution snapshot.
  latest_.stop = run_->requested.load();
  latest_.stop_id = run_->request_id;
  if (latest_.stop == Stop::Revoke && latest_.reason == Reason::Operator)
    latest_.reason = Reason::Revoked;
  if (!done) return;
  if (latest_.mode == Mode::Fault)
    failed_ = true;
  else if (!latest_.retained)
    retire();
}

State MotionController::state()
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  return latest_;
}

Time MotionController::epoch()
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  return epoch_;
}

Result MotionController::reserveExternal(const Key & k)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  auto result = gate(Mode::External, k);
  if (result != Result::Accepted) return result;
  external_ = k;
  latest_ = {};
  latest_.mode = Mode::External;
  latest_.key = k;
  latest_.command = hold_;
  return Result::Accepted;
}

Result MotionController::releaseExternal(
  const Key & k, const JointPoint & hold, const Feedback * f, std::size_t n, Time now)
{
  std::lock_guard<std::mutex> guard(ingress_);
  if (!external_.owner || !(external_ == k)) return Result::WrongOwner;
  if (!stationary(hold, f, n, now)) return Result::Unsettled;
  Feedback anchor = f[n - 1];
  anchor.position = hold.positions;
  if (!validFeedback(anchor, now, cfg_.limits)) return Result::Invalid;
  external_ = {};
  ++epoch_;
  hold_ = hold;
  latest_ = {};
  latest_.command = hold;
  return Result::Accepted;
}

Result MotionController::heldTask(
  const Key & k, const Values & expected, const Feedback * f, std::size_t n, Time now) const
{
  if (failed_) return Result::Fault;
  if (!run_ || !(latest_.key == k)) return Result::WrongOwner;
  if (
    !run_->done.load() || !latest_.retained || !latest_.measured_stopped ||
    latest_.command.positions != expected || !stationary(latest_.command, f, n, now) ||
    f[n - 1].stamp_ns < latest_.feedback_stamp)
    return Result::Unsettled;
  return Result::Accepted;
}

Result MotionController::releaseTask(
  const Key & k, const Values & expected, const Feedback * f, std::size_t n, Time now)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  const auto result = heldTask(k, expected, f, n, now);
  if (result != Result::Accepted) return result;
  retire();
  return Result::Accepted;
}

bool MotionController::trace(const Key & k, ExecutedTrace & out)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  out = {};
  auto * r = run_ && run_->done.load() && run_->rt.key == k ? run_.get() : completed_.get();
  if (!r || !(r->rt.key == k) || !r->rt.complete || r->rt.shadow) return false;
  out.key = k;
  out.names = cfg_.joints;
  out.group = r->rt.group;
  out.trace_id = r->rt.trace_id;
  out.last_write = r->rt.writes;
  out.samples.assign(r->samples.begin(), r->samples.begin() + r->rt.writes);
  out.complete = true;
  out.shadow = r->rt.shadow;
  return true;
}

Result MotionController::servo(
  const ServoInput & input, const Feedback * frames, std::size_t n, Time now)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  const auto & k = input.key;
  auto result = gate(Mode::Servo, k);
  if (result != Result::Accepted) return result;
  if (!frames || !n) return Result::Unsettled;
  const auto & p = input.permission;
  if (p.owner != k.owner || p.epoch != k.epoch || p.id != k.epoch) return Result::WrongOwner;
  if (p.group != Group::Right && p.group != Group::Left && p.group != Group::IndependentBoxes)
    return Result::Invalid;
  if (run_ && p.group != run_->binding.group) return Result::WrongOwner;
  if (p.group != Group::IndependentBoxes) {
    if (p.hold_timeout_ns) return Result::Invalid;
    for (const auto & b : p.bindings) {
      if (b.session || b.calibration || b.permit || b.permit_end_ns) return Result::Invalid;
    }
  }
  Target target = input.target;
  target.velocity = {};
  std::array<bool, kBothAxes> seen{};
  const auto count = p.group == Group::IndependentBoxes ? kBothAxes : kArmAxes;
  const auto end = cfg_.joints.begin() + kBothAxes;
  for (std::size_t i = 0; i < count; ++i) {
    const auto it = std::find(cfg_.joints.begin(), end, input.names[i]);
    const auto index = static_cast<std::size_t>(it - cfg_.joints.begin());
    if (it == end || seen[index] || !participates(p.group, index)) return Result::Invalid;
    seen[index] = true;
    target.velocity[index] = input.target.velocity[i];
  }
  for (std::size_t i = count; i < kAxisCount; ++i)
    if (input.target.velocity[i] != 0. || (i < kBothAxes && !input.names[i].empty()))
      return Result::Invalid;
  std::unique_ptr<Run> candidate;
  if (!run_) {
    candidate = std::make_unique<Run>();
    if (
      !candidate->servo.configure(cfg_.limits) ||
      !candidate->servo.acquire(p, hold_, frames, n, now))
      return Result::Unsettled;
    if (cfg_.output == Output::Mock) candidate->samples.resize(cfg_.trace_capacity);
    candidate->binding = p;
    candidate->rt.key = k;
    candidate->rt.mode = Mode::Servo;
    candidate->rt.group = p.group;
    candidate->rt.retained = input.retain_task;
    candidate->rt.shadow = cfg_.output == Output::Shadow;
    candidate->rt.command = hold_;
    candidate->rt.trace_id = epoch_;
    candidate->last_tick = now;
    candidate->last_frame = frames[n - 1].frame;
    candidate->last_stamp = frames[n - 1].stamp_ns;
  }
  auto & r = candidate ? *candidate : *run_;
  if (
    p.permit != r.binding.permit || p.valid_until_ns != r.binding.valid_until_ns ||
    p.lower != r.binding.lower || p.upper != r.binding.upper || p.model != r.binding.model ||
    p.scene != r.binding.scene || p.calibration != r.binding.calibration ||
    p.payload != r.binding.payload ||
    input.retain_task != (candidate ? candidate->rt.retained : latest_.retained))
    return Result::WrongOwner;
  if (p.group == Group::IndependentBoxes) {
    if (p.hold_timeout_ns != r.binding.hold_timeout_ns) return Result::WrongOwner;
    for (std::size_t i = 0; i < 2; ++i) {
      const auto &a = p.bindings[i], &b = r.binding.bindings[i];
      if (
        a.session != b.session || a.calibration != b.calibration || a.permit != b.permit ||
        a.permit_end_ns != b.permit_end_ns)
        return Result::WrongOwner;
    }
  }
  const auto accepted = r.servo.submit(target, frames[n - 1], now);
  if (accepted == Acceptance::Stale) return Result::Stale;
  if (accepted == Acceptance::Inactive) return Result::Stopping;
  if (accepted != Acceptance::Accepted) return Result::Invalid;
  r.received.store(target.sequence);
  if (candidate) claim(std::move(candidate));
  return Result::Accepted;
}

Result MotionController::rolling(
  const RollingInput & input, const Feedback * f, std::size_t n, Time now)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  const auto result = gate(Mode::Rolling, input.key);
  return result == Result::Accepted ? admitRolling(input, f, n, now, false) : result;
}

Result MotionController::handoffRolling(
  const Key & key, const Values & q, const RollingInput & input, const Feedback * f, std::size_t n,
  Time now)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  auto result = heldTask(key, q, f, n, now);
  if (result != Result::Accepted) return result;
  if (
    latest_.reason != Reason::Operator || latest_.stop != Stop::Finish ||
    run_->requested.load() != Stop::Finish || !latest_.complete || !validKey(input.key) ||
    input.key.task != key.task || input.key.owner != key.owner || input.key.epoch != epoch_ + 1 ||
    input.key.epoch == std::numeric_limits<Time>::max())
    return Result::WrongOwner;
  if (
    input.points.empty() || input.points.front().positions != q ||
    input.points.front().velocities != Values{})
    return Result::Invalid;
  return admitRolling(input, f, n, now, true);
}

Result MotionController::admitRolling(
  const RollingInput & input, const Feedback * f, std::size_t n, Time now, bool handoff)
{
  if (
    !input.sequence || input.points.size() < 2 || input.points.size() > cfg_.buffer.capacity ||
    input.points.size() > 256U || !f || !n || !validFeedback(f[n - 1], now, cfg_.limits))
    return Result::Invalid;
  if (
    input.replace_ns < now || input.replace_ns - now < cfg_.rolling.replace_lead_ns ||
    input.replace_ns - now > cfg_.buffer.max_horizon_ns ||
    input.replace_ns > static_cast<Time>(std::numeric_limits<std::int64_t>::max()))
    return Result::Late;
  std::unique_ptr<Run> candidate;
  if (!run_ || handoff) {
    auto anchor = handoff ? latest_.command : hold_;
    anchor.time_ns = 0;
    anchor.accelerations.fill(0.);
    if (!stationary(anchor, f, n, now)) return Result::Unsettled;
    candidate = std::make_unique<Run>();
    auto & r = *candidate;
    if (
      !r.buffer.configure(cfg_.buffer, cfg_.limits.motion) || !r.buffer.reset(anchor) ||
      !r.rolling.configure(cfg_.rolling, cfg_.limits.motion) ||
      !r.rolling.activate(anchor, f[n - 1].position, cfg_.limits.anchor_error) ||
      !r.rolling.startSession(
        r.rolling.sessionEpoch() + 1, 1, static_cast<std::int64_t>(input.replace_ns)))
      return Result::Invalid;
    r.origin = input.replace_ns;
    r.last_tick = now;
    r.last_frame = f[n - 1].frame;
    r.last_stamp = f[n - 1].stamp_ns;
    r.rt.command = anchor;
    r.rt.mode = Mode::Rolling;
    r.rt.key = input.key;
    r.rt.shadow = cfg_.output == Output::Shadow;
  }
  auto & r = candidate ? *candidate : *run_;
  if (input.sequence <= r.received.load()) return Result::Stale;
  if (input.replace_ns < r.origin) return Result::Late;
  const auto offset = input.replace_ns - r.origin;
  std::vector<PointView> points;
  points.reserve(input.points.size());
  for (const auto & p : input.points) {
    if (p.time_ns > std::numeric_limits<Time>::max() - offset) return Result::Invalid;
    points.push_back(
      {offset + p.time_ns, p.positions.data(), kAxisCount, p.velocities.data(), kAxisCount});
  }
  AdmissionContext ctx;
  TrajectoryImage image;
  if (!r.rolling.readAdmissionContext(now, ctx)) return Result::Unsettled;
  const auto code =
    r.buffer.prepare({offset, points.data(), points.size(), input.final}, ctx, image);
  if (code != RejectCode::kNone)
    return code == RejectCode::kLateReplace ? Result::Late : Result::Invalid;
  if (
    !r.rolling.readAdmissionContext(now, ctx) || r.closing.load() ||
    r.buffer.commit(image, ctx) != RejectCode::kNone)
    return Result::Late;
  if (!r.rolling.publishTrajectory(r.rolling.sessionEpoch(), r.buffer.image(), now)) {
    if (!candidate) r.requested.store(Stop::Revoke);
    return Result::Fault;
  }
  r.received.store(input.sequence);
  if (candidate) {
    if (handoff) retire();
    claim(std::move(candidate));
  }
  return Result::Accepted;
}

Result MotionController::holdSide(const Key & key, Side side, Time id)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  const auto result = gate(Mode::Servo, key);
  if (result != Result::Accepted) return result;
  if (
    !run_ || run_->binding.group != Group::IndependentBoxes || !id ||
    (side != Side::Right && side != Side::Left))
    return Result::Invalid;
  auto & r = *run_;
  if (r.hold_id)
    return r.hold_id == id && r.requested_side == side ? Result::Repeated : Result::Invalid;
  if (!r.servo.requestHold(side, id)) return Result::Stopping;
  r.hold_id = id;
  r.requested_side = side;
  return Result::Accepted;
}

Result MotionController::stop(const Key & key, Time request_id, bool revoke)
{
  std::lock_guard<std::mutex> guard(ingress_);
  collect();
  if (!request_id || !validKey(key)) return Result::Invalid;
  if (failed_) return Result::Fault;
  if (!run_ || !(key == latest_.key)) {
    if (completed_ && key == completed_->rt.key && completed_->request_id == request_id)
      return Result::Repeated;
    return key.epoch == epoch_ ? Result::WrongOwner : Result::WrongEpoch;
  }
  auto & r = *run_;
  if (r.request_id == request_id && (!revoke || r.requested.load() == Stop::Revoke))
    return Result::Repeated;
  if (r.done.load()) {
    if (revoke && r.rt.retained) {
      r.requested.store(Stop::Revoke);
      r.request_id = request_id;
      return Result::Accepted;
    }
    return Result::Stopping;
  }
  if (!revoke && (r.closing.load() || r.requested.load() != Stop::None)) return Result::Stopping;
  r.request_id = request_id;
  r.requested.store(revoke ? Stop::Revoke : Stop::Finish);
  if (latest_.mode == Mode::Servo) r.servo.requestStop(revoke);
  return Result::Accepted;
}

bool MotionController::record(
  Run & r, Time now, const Feedback & f, const JointPoint & point) noexcept
{
  auto & s = r.rt;
  const bool capture = !s.shadow && s.mode == Mode::Servo;
  if (capture && s.writes >= r.samples.size()) return false;
  auto & count = s.shadow ? s.predictions : s.writes;
  const Time seq = count + 1;
  if (!s.shadow && (!writer_ || writer_(context_, seq, point) != WriteResult::Confirmed))
    return false;
  if (!count) r.start = now;
  if (!s.first_change && point.positions != s.command.positions) s.first_change = seq;
  s.command = point;
  count = seq;
  s.elapsed_ns = now - r.start;
  if (capture) r.samples[seq - 1] = {seq, s.elapsed_ns, point, f.position};
  return true;
}

WriteResult MotionController::writeServo(void * ctx, Time, const JointPoint & point) noexcept
{
  auto & r = *static_cast<Run *>(ctx);
  // A shadow sample is a prediction, never a hardware write acknowledgement.
  if (r.rt.command_held) return WriteResult::Confirmed;
  return r.controller->record(r, r.current, *r.feedback, point) ? WriteResult::Confirmed
                                                                : WriteResult::Failed;
}

bool MotionController::stepServo(Run & r, Time now, const Feedback & f) noexcept
{
  auto & s = r.rt;
  if (
    !s.command_held &&
    cfg_.trace_capacity - (s.shadow ? s.predictions : s.writes) <= brake_reserve_ &&
    !r.closing.load()) {
    Stop empty = Stop::None;
    r.requested.compare_exchange_strong(empty, Stop::Capacity);
    r.servo.requestStop();
  }
  r.current = now;
  r.feedback = &f;
  const bool ok = r.servo.tick(now, f, writeServo, &r, true);
  r.feedback = nullptr;
  const auto & servo = r.servo.status();
  s.reason = servo.reason;
  s.age_ns = servo.source_age_ns;
  s.limited = servo.limited;
  s.adopted = servo.adopted;
  s.adopted_sources = servo.adopted_sources;
  s.hold = servo.hold;
  if (!s.shadow) {
    s.first_write = servo.first_written;
    s.written_sequence = servo.written_sequence;
  }
  if (!ok) return false;
  if (servo.phase == Phase::Stopping || servo.phase == Phase::Held) r.closing.store(true);
  s.command_held = servo.phase == Phase::Held;
  s.measured_stopped = servo.settled;
  return true;
}

bool MotionController::stepRolling(Run & r, Time now, const Feedback & f, Time dt) noexcept
{
  auto & s = r.rt;
  const auto request = r.requested.load();
  const bool cancel = request != Stop::None;
  if (!r.rolling.tick(
        static_cast<std::int64_t>(now), now, static_cast<std::int64_t>(dt),
        cancel ? StopReason::kControllerDeactivated : StopReason::kNone))
    return false;
  const auto phase = r.rolling.state();
  if (phase == SessionState::kStopping || phase == SessionState::kHolding) r.closing.store(true);
  if (!s.command_held && !record(r, now, f, r.rolling.desired())) {
    s.reason = Reason::WriteFailure;
    return false;
  }
  r.rolling.publishState(now);
  s.rolling_reason = r.rolling.stopReason();
  s.command_held = phase == SessionState::kHolding;
  if (cancel) s.reason = request == Stop::Revoke ? Reason::Revoked : Reason::Operator;
  if (
    s.rolling_reason == StopReason::kInternalInvariant ||
    s.rolling_reason == StopReason::kClockAnomaly)
    s.reason = Reason::Solver;
  return true;
}

bool MotionController::settle(Run & r, Time now, const Feedback & f) noexcept
{
  auto & s = r.rt;
  if (!r.held_since) r.held_since = now;
  if (s.mode == Mode::Rolling) {
    if (
      f.stamp_ns <= r.held_since || !near(f.velocity, {}, cfg_.limits.settled_velocity) ||
      !near(f.position, s.command.positions, cfg_.limits.anchor_error)) {
      r.settled_since = 0;
    } else if (!r.settled_since)
      r.settled_since = f.stamp_ns;
    s.measured_stopped = r.settled_since && f.stamp_ns - r.settled_since >= cfg_.limits.settle_ns;
  }
  return s.measured_stopped || now - r.held_since < cfg_.settle_timeout_ns;
}

bool MotionController::fail(Run & r, Reason reason) noexcept
{
  r.rt.reason = reason;
  r.rt.mode = Mode::Fault;
  r.rt.measured_stopped = false;
  r.rt.complete = false;
  r.rt.hold.measured_stopped = false;
  r.closing.store(true);
  active_ = nullptr;
  r.done.store(true, std::memory_order_release);
  return false;
}

bool MotionController::update(Time now, const Feedback & f) noexcept
{
  if (!active_) active_ = pending_.exchange(nullptr, std::memory_order_acq_rel);
  if (!active_) return true;
  auto & r = *active_;
  auto & s = r.rt;
  if (
    now <= r.last_tick || now - r.last_tick < cfg_.limits.min_period_ns ||
    now - r.last_tick > cfg_.limits.max_period_ns ||
    now > static_cast<Time>(std::numeric_limits<std::int64_t>::max()))
    return fail(r, Reason::Clock);
  const Time dt = now - r.last_tick;
  if (
    !validFeedback(f, now, cfg_.limits) || f.frame < r.last_frame || f.stamp_ns < r.last_stamp ||
    (f.frame == r.last_frame) != (f.stamp_ns == r.last_stamp))
    return fail(r, Reason::Feedback);
  if (
    f.frame != r.last_frame &&
    (f.frame - 1 != r.last_frame || f.stamp_ns - r.last_stamp > cfg_.limits.max_feedback_gap_ns))
    r.settled_since = 0;
  r.last_frame = f.frame;
  r.last_stamp = f.stamp_ns;
  r.last_tick = now;
  s.feedback_stamp = f.stamp_ns;
  s.actual = f.position;
  for (std::size_t i = 0; i < kAxisCount; ++i) s.error[i] = f.position[i] - s.command.positions[i];
  if (!near(f.position, s.command.positions, cfg_.limits.tracking_error))
    return fail(r, Reason::TrackingError);
  if (!(s.mode == Mode::Servo ? stepServo(r, now, f) : stepRolling(r, now, f, dt)))
    return fail(r, s.reason == Reason::None ? Reason::Solver : s.reason);
  if (s.command_held) {
    if (!settle(r, now, f)) return fail(r, Reason::TrackingError);
    if (s.measured_stopped) {
      if (s.reason == Reason::Solver) return fail(r, Reason::Solver);
      s.complete =
        !s.shadow && s.mode == Mode::Servo && s.writes > 0 && s.command.velocities == Values{};
      active_ = nullptr;
      r.done.store(true, std::memory_order_release);
      return true;
    }
  }
  r.reports.writingSlot() = s;
  r.reports.publish();
  return true;
}
}  // namespace ctrl_rolling_trajectory::servo
