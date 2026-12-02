#include "ctrl_swerve/twist_executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace ctrl_swerve::coordinated
{
namespace
{
bool positive(double value) noexcept {return std::isfinite(value) && value > 0.0;}

double seconds(std::int64_t end, std::int64_t begin) noexcept
{
  return static_cast<double>((static_cast<long double>(end) - begin) * 1e-9L);
}

std::int64_t nanoseconds(double value) noexcept
{
  return static_cast<std::int64_t>(std::ceil(static_cast<long double>(value) * 1e9L));
}

bool zero_body(const BodyVector & value) noexcept
{
  return value[0] == 0.0 && value[1] == 0.0 && value[2] == 0.0;
}

// The worker branches at exactly the base plan's state; the RT handoff instant differs from
// the planned branch time by at most a nanosecond of rounding.
bool continuous(const Sample & a, const Sample & b) noexcept
{
  constexpr double tolerance = 1e-6;
  for (std::size_t k = 0; k < 3; ++k) {
    if (!(std::abs(a.velocity[k] - b.velocity[k]) <= tolerance) ||
      !(std::abs(a.acceleration[k] - b.acceleration[k]) <= tolerance))
    {
      return false;
    }
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    if (!(std::abs(a.steering_angle[i] - b.steering_angle[i]) <= tolerance) ||
      !(std::abs(a.steering_rate[i] - b.steering_rate[i]) <= tolerance) ||
      !(std::abs(a.steering_acceleration[i] - b.steering_acceleration[i]) <= tolerance) ||
      !(std::abs(a.wheel_speed[i] - b.wheel_speed[i]) <= tolerance))
    {
      return false;
    }
  }
  return true;
}

bool moving_plan(const TransitionPlan & plan) noexcept
{
  return plan.has_stop || plan.has_steer || plan.has_motion;
}
}  // namespace

TwistExecutor::TwistExecutor(const Geometry & geometry, const Limits & limits,
  const GovernorOptions & options, const TwistTiming & timing)
: geometry_(geometry), limits_(limits), options_(options), timing_(timing)
{
  if (!positive(timing.handoff_lead_s) || !positive(timing.command_timeout_s) ||
    !positive(timing.retry_interval_s) || !valid_limits(limits))
  {
    throw std::invalid_argument(
      "Twist governor lead, command timeout, retry and every limit must be positive");
  }
}

TwistExecutor::~TwistExecutor() {deactivate();}

void TwistExecutor::activate(const std::array<double, kSwerveModuleCount> & angles)
{
  deactivate();
  for (auto & slot : slots_) {slot.state.store(free_slot);}
  state_ = {};
  active_ = staged_ = -1;
  rest_pending_ = true;
  resume_from_hold_ = false;
  rest_angles_ = angles;
  plannable_.store(-1);
  rt_now_ns_.store(0);
  block_before_ns_.store(0);
  last_command_ns_.store(0);
  {
    std::lock_guard<std::mutex> guard(target_mutex_);
    target_ = {};
  }
  failed_base_ = 0;
  failed_at_ns_ = 0;
  running_.store(true);
  worker_ = std::thread(&TwistExecutor::work, this);
}

void TwistExecutor::deactivate()
{
  running_.store(false, std::memory_order_release);
  if (worker_.joinable()) {worker_.join();}
}

void TwistExecutor::set_target(const BodyVector & target, std::int64_t received_ns)
{
  std::lock_guard<std::mutex> guard(target_mutex_);
  target_ = {target, received_ns};
  last_command_ns_.store(received_ns, std::memory_order_release);
}

TwistWorkerStatistics TwistExecutor::statistics() const noexcept
{
  return {plans_.load(), infeasible_.load(), static_cast<double>(last_plan_ns_.load()) * 1e-9,
    static_cast<double>(max_plan_ns_.load()) * 1e-9};
}

int TwistExecutor::claim() noexcept
{
  for (std::size_t i = 0; i < kSlots; ++i) {
    unsigned expected = free_slot;
    if (slots_[i].state.compare_exchange_strong(expected, writing, std::memory_order_acq_rel)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void TwistExecutor::retire(int index) noexcept
{
  if (index >= 0) {
    slots_[static_cast<std::size_t>(index)].state.store(retired, std::memory_order_release);
  }
}

void TwistExecutor::work()
{
  while (running_.load(std::memory_order_acquire)) {
    if (!plan_once()) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
  }
}

bool TwistExecutor::plan_once()
{
  const auto now = rt_now_ns_.load(std::memory_order_acquire);
  if (now == 0) {return false;}
  // Only the worker frees slots, and it reads none at this point.
  for (auto & slot : slots_) {
    unsigned expected = retired;
    slot.state.compare_exchange_strong(expected, free_slot, std::memory_order_acq_rel);
  }
  for (const auto & slot : slots_) {
    const auto state = slot.state.load(std::memory_order_acquire);
    if (state == ready || state == staged) {return false;}  // one handoff in flight
  }
  const int base_index = plannable_.load(std::memory_order_acquire);
  if (base_index < 0) {return false;}
  Target target;
  {
    std::lock_guard<std::mutex> guard(target_mutex_);
    target = target_;
  }
  // A stale stream is the RT step's to stop; the worker never extends it.
  if (target.received_ns <= block_before_ns_.load(std::memory_order_acquire) ||
    seconds(now, target.received_ns) > timing_.command_timeout_s)
  {
    return false;
  }
  const auto & base = slots_[static_cast<std::size_t>(base_index)];
  if (base.target == target.velocity) {return false;}
  if (failed_base_ == base.id && failed_target_ == target.velocity &&
    seconds(now, failed_at_ns_) < timing_.retry_interval_s)
  {
    return false;
  }
  const double handoff = seconds(now, base.start_ns) + timing_.handoff_lead_s;
  const double branch = next_replan_s(base.plan, handoff);
  const auto started = std::chrono::steady_clock::now();
  TransitionPlan plan;
  const auto status = plan_from_plan(
    geometry_, limits_, base.plan, branch, target.velocity, options_, plan);
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now() - started).count();
  plans_.fetch_add(1);
  last_plan_ns_.store(elapsed);
  if (elapsed > max_plan_ns_.load()) {max_plan_ns_.store(elapsed);}
  if (status != TransitionStatus::ready) {
    infeasible_.fetch_add(1);
    failed_base_ = base.id;
    failed_target_ = target.velocity;
    failed_at_ns_ = now;
    return false;
  }
  const int index = claim();
  if (index < 0) {return false;}
  auto & slot = slots_[static_cast<std::size_t>(index)];
  slot.plan = plan;
  slot.start_ns = base.start_ns + nanoseconds(branch);
  slot.id = next_id_.fetch_add(1) + 1;
  slot.base_id = base.id;
  slot.target = target.velocity;
  slot.state.store(ready, std::memory_order_release);
  return true;
}

bool TwistExecutor::install_rest(
  const std::array<double, kSwerveModuleCount> & angles, std::int64_t now_ns) noexcept
{
  const int index = claim();
  if (index < 0) {return false;}
  auto & slot = slots_[static_cast<std::size_t>(index)];
  slot.plan = TransitionPlan{};
  slot.plan.steer_from = angles;
  slot.start_ns = now_ns;
  slot.id = next_id_.fetch_add(1) + 1;
  slot.base_id = 0;
  slot.target = {};
  slot.state.store(active, std::memory_order_release);
  retire(active_);
  active_ = index;
  plannable_.store(index, std::memory_order_release);
  return true;
}

void TwistExecutor::block(std::int64_t now_ns) noexcept
{
  plannable_.store(-1, std::memory_order_release);
  for (auto & slot : slots_) {
    unsigned expected = ready;
    slot.state.compare_exchange_strong(expected, retired, std::memory_order_acq_rel);
  }
  retire(staged_);
  retire(active_);
  staged_ = active_ = -1;
  rest_pending_ = resume_from_hold_ = true;
  block_before_ns_.store(now_ns, std::memory_order_release);
  state_.phase = TwistPhase::blocked;
  state_.reference_valid = false;
  state_.active_plan = 0;
}

const TwistExecutorState & TwistExecutor::step(std::int64_t now_ns, bool healthy,
  const std::array<double, kSwerveModuleCount> & hold_angles) noexcept
{
  rt_now_ns_.store(now_ns, std::memory_order_release);
  if (!healthy) {
    block(now_ns);
    return state_;
  }
  if (rest_pending_ && resume_from_hold_) {
    // Resume from where the wheels are held, not from a reference that was abandoned.
    rest_angles_ = hold_angles;
    resume_from_hold_ = false;
  }
  if (rest_pending_) {
    if (install_rest(rest_angles_, now_ns)) {
      rest_pending_ = false;
      state_.phase = TwistPhase::holding;
    } else {
      state_.phase = TwistPhase::holding;
      state_.reference = Sample{};
      state_.reference.steering_angle = rest_angles_;
      state_.reference_valid = true;
      return state_;
    }
  }
  auto & current = slots_[static_cast<std::size_t>(active_)];

  // Stale Twist stream: brake the moving plan here, without the worker.
  if (state_.phase == TwistPhase::transition && !zero_body(current.target) &&
    seconds(now_ns, last_command_ns_.load(std::memory_order_acquire)) > timing_.command_timeout_s)
  {
    PlanStop stop;
    if (!begin_plan_stop(current.plan, seconds(now_ns, current.start_ns), limits_, stop)) {
      block(now_ns);
      return state_;
    }
    stop_ = stop;
    stop_started_ns_ = now_ns;
    state_.phase = TwistPhase::stopping;
    plannable_.store(-1, std::memory_order_release);
    for (auto & slot : slots_) {
      unsigned expected = ready;
      slot.state.compare_exchange_strong(expected, retired, std::memory_order_acq_rel);
    }
    retire(staged_);
    staged_ = -1;
  }

  // Candidate handoffs from the worker.
  for (std::size_t i = 0; i < kSlots; ++i) {
    auto & slot = slots_[i];
    if (slot.state.load(std::memory_order_acquire) != ready) {continue;}
    TwistReject reason = TwistReject::none;
    if (state_.phase == TwistPhase::stopping || staged_ >= 0 || slot.base_id != current.id) {
      reason = TwistReject::base_changed;
    } else if (slot.start_ns <= now_ns) {
      reason = TwistReject::late;
    } else {
      Sample before, after;
      if (!sample_plan(current.plan, seconds(slot.start_ns, current.start_ns), before) ||
        !sample_plan(slot.plan, 0.0, after) || !continuous(before, after))
      {
        reason = TwistReject::continuity;
      }
    }
    if (reason == TwistReject::none) {
      slot.state.store(staged, std::memory_order_release);
      staged_ = static_cast<int>(i);
    } else {
      retire(static_cast<int>(i));
      state_.last_reject = reason;
      ++state_.rejected_plans;
    }
  }
  if (staged_ >= 0 && now_ns >= slots_[static_cast<std::size_t>(staged_)].start_ns) {
    retire(active_);
    active_ = staged_;
    staged_ = -1;
    slots_[static_cast<std::size_t>(active_)].state.store(active, std::memory_order_release);
    plannable_.store(active_, std::memory_order_release);
  }

  const auto & executing = slots_[static_cast<std::size_t>(active_)];
  bool valid = false;
  if (state_.phase == TwistPhase::stopping) {
    const double since = seconds(now_ns, stop_started_ns_);
    valid = sample_plan_stop(executing.plan, stop_, since, state_.reference);
    if (valid && since >= stop_.duration_s && install_rest(state_.reference.steering_angle, now_ns)) {
      state_.phase = TwistPhase::holding;
    }
  } else {
    const double elapsed = seconds(now_ns, executing.start_ns);
    valid = sample_plan(executing.plan, elapsed, state_.reference);
    // A plan to a zero target has come to rest once its time to target has passed.
    const bool resting = !moving_plan(executing.plan) ||
      (zero_body(executing.target) && elapsed >= executing.plan.time_to_target_s);
    state_.phase = resting ? TwistPhase::holding : TwistPhase::transition;
  }
  const auto & shown = slots_[static_cast<std::size_t>(active_)];
  state_.reference_valid = valid;
  state_.active_plan = shown.id;
  state_.strategy = shown.plan.strategy;
  state_.target = shown.target;
  state_.time_to_target_s = shown.plan.time_to_target_s;
  return state_;
}
}  // namespace ctrl_swerve::coordinated
