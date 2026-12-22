#include "ctrl_whole_body_rolling/whole_body_rolling_execution.hpp"

namespace ctrl_whole_body_rolling
{

bool WholeBodyRollingExecution::configure(const WholeBodyExecutionConfiguration & configuration)
{
  configured_ = ctrl_swerve::coordinated::valid_limits(configuration.base_limits) &&
                upper_.configure(configuration.upper, configuration.upper_envelope);
  base_.emplace(configuration.base_limits, configuration.base_handoff_margin_s);
  return configured_;
}

bool WholeBodyRollingExecution::reset(
  const ActivationSession & activation_session, std::uint64_t generation, std::uint64_t epoch,
  const ctrl_rolling_trajectory::JointPoint & upper_anchor, std::uint64_t base_epoch,
  const std::array<double, ctrl_swerve::kSwerveModuleCount> & base_angles,
  std::uint64_t base_steady_now_ns) noexcept
{
  if (!configured_ || !base_) {
    return false;
  }
  if (!coordinator_.begin(activation_session, generation, epoch)) {
    return false;
  }
  if (!upper_.reset(upper_anchor)) {
    return false;
  }
  base_->reset(base_epoch, base_angles, base_steady_now_ns);
  status_ = {};
  grant_generation_ = 0;
  ending_ = {};
  status_.epoch = epoch;
  status_.upper = upper_.status();
  status_.base = base_->status();
  return !status_.base.fault;
}

InstallResult WholeBodyRollingExecution::install(
  const WholeBodyCandidate & candidate,
  const ctrl_rolling_trajectory::TrajectoryImage * upper_image,
  const ctrl_swerve::ChassisTrajectoryImage * base_image, std::uint64_t now_ns) noexcept
{
  if (
    !configured_ || !base_ || upper_.status().fault || base_->status().fault ||
    (coordinator_.stop_latched() &&
     (upper_.status().state != ctrl_rolling_trajectory::SessionState::kHolding ||
      base_->status().phase != ctrl_swerve::ChassisTrajectoryState::holding))) {
    return InstallResult::engine_not_ready;
  }
  const auto prepared = coordinator_.prepare(candidate);
  if (prepared != InstallResult::accepted) {
    return prepared;
  }

  // Upper staging is reversible. The executor performs the last fallible operation, including
  // the original clock, revision and stop-reserve checks. Only infallible commits follow.
  const bool upper_ready =
    candidate.upper_preserved || (upper_image && upper_.stage(*upper_image, now_ns));
  const bool base_ready =
    candidate.base_preserved ||
    (upper_ready && base_image && base_image->sequence == candidate.identity.sequence &&
     base_->try_install(*base_image, static_cast<std::int64_t>(now_ns)));
  if (coordinator_.install(upper_ready, base_ready) != InstallResult::accepted) {
    upper_.discard_staged();
    return InstallResult::engine_not_ready;
  }
  upper_.commit_staged(candidate.identity.sequence, now_ns);
  status_.upper_final = coordinator_.upper_final();
  status_.base_final = coordinator_.base_final();
  status_.combined = coordinator_.combined();
  grant_generation_ = candidate.grant_generation;
  status_.first_stop_side = StopSide::none;
  status_.outcome = WholeBodyOutcome::running;
  status_.timeline_revision = coordinator_.timeline_revision();
  return InstallResult::accepted;
}

EngineStatus WholeBodyRollingExecution::to_engine_status(
  const ctrl_rolling_trajectory::UpperEngineStatus & status) noexcept
{
  EngineStatus result{};
  result.phase =
    status.fault || status.state == ctrl_rolling_trajectory::SessionState::kTerminated
      ? EnginePhase::fault
    : status.state == ctrl_rolling_trajectory::SessionState::kStopping ? EnginePhase::stopping
    : status.state == ctrl_rolling_trajectory::SessionState::kRunning  ? EnginePhase::tracking
                                                                       : EnginePhase::holding;
  result.stop_cause = status.fault                ? EngineStopCause::fault
                      : status.protection_stop    ? EngineStopCause::protected_stop
                      : status.planned_completion ? EngineStopCause::planned_completion
                                                  : EngineStopCause::none;
  result.active_sequence = status.active_sequence;
  result.reference_valid = status.reference_valid;
  return result;
}

EngineStatus WholeBodyRollingExecution::to_engine_status(const SwerveEngineStatus & status) noexcept
{
  EngineStatus result{};
  result.phase =
    status.fault                                                    ? EnginePhase::fault
    : status.phase == ctrl_swerve::ChassisTrajectoryState::stopping ? EnginePhase::stopping
    : status.phase == ctrl_swerve::ChassisTrajectoryState::track    ? EnginePhase::tracking
                                                                    : EnginePhase::holding;
  result.stop_cause = status.fault                ? EngineStopCause::fault
                      : status.protection_stop    ? EngineStopCause::protected_stop
                      : status.planned_completion ? EngineStopCause::planned_completion
                                                  : EngineStopCause::none;
  result.active_sequence = status.active_sequence;
  result.timeline_revision = status.timeline_revision;
  result.reference_valid = status.reference_valid;
  return result;
}

void WholeBodyRollingExecution::cancel(
  std::uint64_t now, bool combined, std::uint64_t grant_generation) noexcept
{
  if (!configured_ || !base_ || status_.outcome == WholeBodyOutcome::fault) {
    return;
  }
  if (coordinator_.stop_latched()) {
    // A STOP can fence the next round's first edit before install clears the old latch.
    if (
      status_.upper.state != ctrl_rolling_trajectory::SessionState::kHolding ||
      status_.base.phase != ctrl_swerve::ChassisTrajectoryState::holding) {
      return;
    }
    const auto id = coordinator_.identity();
    if (!coordinator_.begin(id.activation_session, id.generation, id.epoch)) {
      return;
    }
  }
  if (!status_.timeline_revision) {
    status_.combined = combined;
    grant_generation_ = grant_generation;
    status_.upper_final = status_.base_final = false;
  }
  stop(now, StopSide::both, WholeBodyOutcome::canceled);
}

void WholeBodyRollingExecution::finish_if_stopped() noexcept
{
  if (!ending_.epoch) {
    return;
  }
  const bool held = status_.upper.state == ctrl_rolling_trajectory::SessionState::kHolding &&
                    status_.base.phase == ctrl_swerve::ChassisTrajectoryState::holding;
  if (!held && status_.outcome != WholeBodyOutcome::fault) {
    return;
  }
  ending_.outcome = status_.outcome;
  ending_.first_stop_side = status_.first_stop_side;
  status_.terminal = ending_;
  ending_ = {};
}

void WholeBodyRollingExecution::stop(
  std::uint64_t now, StopSide side, WholeBodyOutcome outcome) noexcept
{
  if (!configured_ || !base_) {
    return;
  }
  if (!coordinator_.stop_latched()) {
    if (status_.combined) {
      ending_ = {grant_generation_, status_.epoch, status_.timeline_revision, outcome, side};
    }
    if (outcome != WholeBodyOutcome::completed) {
      upper_.stop_now(now);
      // A first edit may have consumed a chassis sequence without ever reaching
      // the executor. Fence its epoch even if HOLDING still reports an older stop.
      const bool cancel_before_install =
        outcome == WholeBodyOutcome::canceled && !status_.timeline_revision &&
        base_->status().phase == ctrl_swerve::ChassisTrajectoryState::holding;
      if (
        cancel_before_install ||
        base_->state().stop_reason == ctrl_swerve::ChassisTrajectoryReason::none) {
        base_->stop_now(static_cast<std::int64_t>(now));
      }
    }
  }
  if (upper_.status().fault || base_->status().fault) {
    outcome = WholeBodyOutcome::fault;
  }
  coordinator_.request_stop(side, outcome);
  status_.epoch = coordinator_.identity().epoch;
  status_.outcome = coordinator_.outcome();
  status_.first_stop_side = coordinator_.first_stop_side();
  status_.timeline_revision = coordinator_.timeline_revision();
  status_.upper = upper_.status();
  status_.base = base_->status();
  finish_if_stopped();
}

bool WholeBodyRollingExecution::step(
  const WholeBodyTimeFrame & time, bool upper_healthy, bool base_healthy) noexcept
{
  if (!configured_ || !base_) {
    return false;
  }
  const auto now = time.steady_now_ns;
  const auto origin = upper_.origin_steady_ns();
  const auto elapsed = now >= origin ? now - origin : 0U;
  if (!upper_healthy || !time.valid) {
    upper_.fail();
  }
  upper_.step({elapsed, now, time.steady_period_ns, time.valid});
  base_->step({now, base_healthy && time.valid});
  status_.upper = upper_.status();
  status_.base = base_->status();
  if (status_.combined && !status_.base_final && status_.base.planned_completion) {
    status_.base.planned_completion = false;
    status_.base.protection_stop = true;
  }
  const auto decision =
    coordinator_.decide(to_engine_status(status_.upper), to_engine_status(status_.base));
  if (
    decision.request_upper_stop || decision.request_base_stop ||
    decision.outcome == WholeBodyOutcome::fault ||
    (decision.outcome == WholeBodyOutcome::completed && !coordinator_.stop_latched())) {
    stop(now, decision.first_stop_side, decision.outcome);
  }
  finish_if_stopped();
  return !status_.upper.fault && !status_.base.fault;
}

}  // namespace ctrl_whole_body_rolling
