#include "hw_can_damiao/head_state_machine.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hw_can_damiao
{
namespace
{

[[nodiscard]] bool any_fault(const std::array<MotorStatus, 2U> & motors) noexcept
{
  return std::any_of(motors.begin(), motors.end(), [](const MotorStatus & motor) {
    return motor.valid && motor.status > 1U;
  });
}

[[nodiscard]] bool all_status(
  const std::array<MotorStatus, 2U> & motors, std::uint8_t expected) noexcept
{
  return std::all_of(motors.begin(), motors.end(), [expected](const MotorStatus & motor) {
    return motor.valid && motor.status == expected;
  });
}

[[nodiscard]] bool none_enabled(const std::array<MotorStatus, 2U> & motors) noexcept
{
  return std::none_of(motors.begin(), motors.end(), [](const MotorStatus & motor) {
    return motor.valid && motor.status == 1U;
  });
}

}  // namespace

HeadStateMachine::HeadStateMachine(
  std::chrono::nanoseconds feedback_timeout, std::chrono::nanoseconds transition_timeout,
  std::optional<EnableHome> home)
: home_(home), feedback_timeout_(feedback_timeout), transition_timeout_(transition_timeout)
{
  if (
    feedback_timeout_ <= std::chrono::nanoseconds::zero() ||
    transition_timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument{"DaMiao head state-machine timeouts must be positive"};
  }
  if (
    home_ &&
    !(home_->index < 2 && std::isfinite(home_->lower) && std::isfinite(home_->upper) &&
      home_->lower < home_->target && home_->target < home_->upper &&
      std::isfinite(home_->position_tolerance) && home_->position_tolerance > 0 &&
      std::isfinite(home_->stopped_velocity) && home_->stopped_velocity > 0 &&
      std::isfinite(home_->speed) && home_->speed > 0 && home_->timeout_margin.count() > 0)) {
    throw std::invalid_argument{"Invalid head homing configuration"};
  }
}

HeadActions HeadStateMachine::step(
  std::chrono::nanoseconds now, bool enable_requested, std::uint64_t reset_generation,
  const std::array<MotorStatus, 2U> & motors)
{
  const bool fresh = all_fresh(now, motors);
  const bool transition_timed_out = now - transition_started_at_ > transition_timeout_;
  const auto within_recovery = [&]() {
    if (!home_) return true;
    const auto & sample = motors[home_->index];
    return std::isfinite(sample.velocity) && sample.position >= home_->lower &&
           sample.position <= home_->upper;
  };
  const auto settled = [&]() {
    const auto & sample = motors[home_->index];
    return std::abs(sample.position - home_->target) <= home_->position_tolerance &&
           std::abs(sample.velocity) <= home_->stopped_velocity;
  };

  switch (phase_) {
    case HandshakePhase::disabled:
      if (any_fault(motors)) {
        return latch_fault();
      }
      if (reset_generation != handled_reset_generation_) {
        handled_reset_generation_ = reset_generation;
      }
      if (enable_requested && fresh && all_status(motors, 0U)) {
        if (!within_recovery()) return latch_fault();
        transition(HandshakePhase::enabling, now);
        return HeadActions{true, true, true, false, false, false};
      }
      return {};

    case HandshakePhase::enabling:
      if (!enable_requested) {
        transition(HandshakePhase::disabling, now);
        return HeadActions{false, false, false, true, false, false};
      }
      if (!fresh || any_fault(motors) || transition_timed_out || !within_recovery()) {
        return latch_fault();
      }
      if (all_received_after_transition(motors) && all_status(motors, 1U)) {
        if (home_ && !settled()) {
          const auto travel = std::chrono::duration<double>(
            std::abs(motors[home_->index].position - home_->target) / home_->speed);
          home_deadline_ =
            now + std::chrono::ceil<std::chrono::nanoseconds>(travel) + home_->timeout_margin;
          transition(HandshakePhase::homing, now);
          HeadActions actions{};
          actions.home_only = true;
          return actions;
        }
        transition(HandshakePhase::enabled, now);
        return HeadActions{true, true, false, false, false, true};
      }
      return HeadActions{false, true, true, false, false, false};

    case HandshakePhase::homing: {
      if (!enable_requested) {
        transition(HandshakePhase::disabling, now);
        return HeadActions{false, false, false, true, false, false};
      }
      if (!fresh || !all_status(motors, 1U) || !within_recovery() || now >= home_deadline_) {
        return latch_fault();
      }
      if (motors[home_->index].received_at > transition_started_at_ && settled()) {
        transition(HandshakePhase::enabled, now);
        return HeadActions{true, true, false, false, false, true};
      }
      HeadActions actions{};
      actions.home_only = true;
      return actions;
    }
    case HandshakePhase::enabled:
      if (!enable_requested) {
        transition(HandshakePhase::disabling, now);
        return HeadActions{false, false, false, true, false, false};
      }
      if (!fresh || any_fault(motors) || !all_status(motors, 1U)) {
        return latch_fault();
      }
      return HeadActions{false, false, false, false, false, true};

    case HandshakePhase::disabling:
      if (!fresh || any_fault(motors) || transition_timed_out) {
        return latch_fault();
      }
      if (all_received_after_transition(motors) && all_status(motors, 0U)) {
        transition(HandshakePhase::disabled, now);
        return {};
      }
      return HeadActions{false, false, false, true, false, false};

    case HandshakePhase::fault_latched:
      if (!enable_requested && reset_generation != handled_reset_generation_) {
        pending_reset_generation_ = reset_generation;
        transition(HandshakePhase::reset_disabling, now);
        return HeadActions{false, false, false, true, false, false};
      }
      return HeadActions{false, false, false, true, false, false};

    case HandshakePhase::reset_disabling:
      if (enable_requested || !fresh || transition_timed_out) {
        return latch_fault();
      }
      if (all_received_after_transition(motors) && none_enabled(motors)) {
        transition(HandshakePhase::resetting, now);
        return HeadActions{false, false, false, false, true, false};
      }
      return HeadActions{false, false, false, true, false, false};

    case HandshakePhase::resetting:
      if (enable_requested || !fresh || transition_timed_out) {
        return latch_fault();
      }
      if (all_received_after_transition(motors) && all_status(motors, 0U)) {
        phase_ = HandshakePhase::disabled;
        fault_latched_ = false;
        handled_reset_generation_ = pending_reset_generation_;
        return {};
      }
      return HeadActions{false, false, false, false, true, false};
  }
  return latch_fault();
}

HandshakePhase HeadStateMachine::phase() const noexcept
{
  return phase_;
}

bool HeadStateMachine::fault_latched() const noexcept
{
  return fault_latched_;
}

std::uint64_t HeadStateMachine::handled_reset_generation() const noexcept
{
  return handled_reset_generation_;
}

HeadActions HeadStateMachine::force_fault() noexcept
{
  return latch_fault();
}

bool HeadStateMachine::all_fresh(
  std::chrono::nanoseconds now, const std::array<MotorStatus, 2U> & motors) const noexcept
{
  return std::all_of(motors.begin(), motors.end(), [&](const MotorStatus & motor) {
    return motor.valid && now >= motor.received_at && now - motor.received_at <= feedback_timeout_;
  });
}

bool HeadStateMachine::all_received_after_transition(
  const std::array<MotorStatus, 2U> & motors) const noexcept
{
  return std::all_of(motors.begin(), motors.end(), [&](const MotorStatus & motor) {
    return motor.valid && motor.received_at > transition_started_at_;
  });
}

void HeadStateMachine::transition(HandshakePhase phase, std::chrono::nanoseconds now) noexcept
{
  phase_ = phase;
  transition_started_at_ = now;
}

HeadActions HeadStateMachine::latch_fault() noexcept
{
  phase_ = HandshakePhase::fault_latched;
  fault_latched_ = true;
  return HeadActions{false, false, false, true, false, false};
}

CommandRateLimiter::CommandRateLimiter(std::chrono::nanoseconds period) : period_(period)
{
  if (period_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument{"DaMiao command period must be positive"};
  }
}

bool CommandRateLimiter::due(std::chrono::nanoseconds now) noexcept
{
  if (
    !last_emitted_at_.has_value() || now < *last_emitted_at_ ||
    now - *last_emitted_at_ >= period_) {
    last_emitted_at_ = now;
    return true;
  }
  return false;
}

void CommandRateLimiter::reset() noexcept
{
  last_emitted_at_.reset();
}

}  // namespace hw_can_damiao
