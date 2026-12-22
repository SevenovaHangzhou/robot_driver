#include "ctrl_whole_body_rolling/whole_body_rolling_coordinator.hpp"

#include <limits>

namespace ctrl_whole_body_rolling
{
bool same_session_generation_epoch(const RollingIdentity & a, const RollingIdentity & b) noexcept
{
  return a.activation_session == b.activation_session && a.generation == b.generation &&
         a.epoch == b.epoch;
}

bool WholeBodyRollingCoordinator::begin(
  const ActivationSession & session, std::uint64_t generation, std::uint64_t epoch) noexcept
{
  if (!generation || !epoch || session == ActivationSession{}) {
    return false;
  }
  *this = {};
  identity_ = {session, generation, epoch, 0, 0};
  active_ = true;
  return true;
}

bool WholeBodyRollingCoordinator::same_identity(const RollingIdentity & value) const noexcept
{
  return active_ && same_session_generation_epoch(value, identity_);
}

InstallResult WholeBodyRollingCoordinator::prepare(const WholeBodyCandidate & candidate) noexcept
{
  if (!active_ || pending_ || outcome_ == WholeBodyOutcome::fault) {
    return InstallResult::busy;
  }
  if (!same_identity(candidate.identity)) {
    return InstallResult::invalid_identity;
  }
  auto & consumed = candidate.independent
                      ? (candidate.upper_present ? upper_sequence_ : base_sequence_)
                      : last_consumed_sequence_;
  if (!candidate.identity.sequence || candidate.identity.sequence <= consumed) {
    return InstallResult::stale_sequence;
  }
  consumed = candidate.identity.sequence;
  if (candidate.identity.base_revision != timeline_revision_) {
    return InstallResult::invalid_identity;
  }
  if (candidate.independent && timeline_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    return InstallResult::busy;
  }
  if (
    (!candidate.upper_present && !candidate.base_present) ||
    candidate.upper_preserved == candidate.upper_present ||
    candidate.base_preserved == candidate.base_present ||
    (candidate.independent && candidate.upper_present && candidate.base_present)) {
    return InstallResult::incomplete;
  }
  if (timeline_revision_ && combined_ == candidate.independent) {
    return InstallResult::busy;
  }
  if (
    !candidate.independent &&
    ((candidate.upper_preserved && (!upper_installed_ || !upper_final_)) ||
     (candidate.base_preserved && (!base_installed_ || !base_final_)))) {
    return InstallResult::incomplete;
  }
  pending_candidate_ = candidate;
  pending_ = true;
  return InstallResult::accepted;
}

InstallResult WholeBodyRollingCoordinator::install(bool upper_ready, bool base_ready) noexcept
{
  if (!pending_) {
    return InstallResult::incomplete;
  }
  pending_ = false;
  if (!upper_ready || !base_ready) {
    return InstallResult::engine_not_ready;
  }
  const auto & candidate = pending_candidate_;
  if (candidate.upper_present) {
    upper_installed_ = true;
    upper_final_ = candidate.upper_final;
  }
  if (candidate.base_present) {
    base_installed_ = true;
    base_final_ = candidate.base_final;
  }
  combined_ = !candidate.independent;
  // Independent streams have separate wire sequences. Only the local edit counter is shared.
  timeline_revision_ = combined_ ? candidate.identity.sequence : timeline_revision_ + 1U;
  outcome_ = WholeBodyOutcome::running;
  first_stop_side_ = StopSide::none;
  stop_latched_ = false;
  return InstallResult::accepted;
}

void WholeBodyRollingCoordinator::request_stop(StopSide side, WholeBodyOutcome outcome) noexcept
{
  if (!active_) {
    return;
  }
  if (stop_latched_) {
    if (outcome == WholeBodyOutcome::fault) {
      outcome_ = outcome;
    }
    return;
  }
  pending_ = upper_installed_ = base_installed_ = false;
  upper_final_ = base_final_ = false;
  timeline_revision_ = last_consumed_sequence_ = upper_sequence_ = base_sequence_ = 0;
  if (identity_.epoch == std::numeric_limits<std::uint64_t>::max()) {
    outcome = WholeBodyOutcome::fault;
  } else {
    ++identity_.epoch;
  }
  outcome_ = outcome;
  first_stop_side_ = side;
  stop_latched_ = true;
}

bool WholeBodyRollingCoordinator::normal_completion(const EngineStatus & s) const noexcept
{
  return s.phase == EnginePhase::holding && s.stop_cause == EngineStopCause::planned_completion;
}
bool WholeBodyRollingCoordinator::protected_stop(const EngineStatus & s) const noexcept
{
  return s.stop_cause == EngineStopCause::protected_stop;
}
bool WholeBodyRollingCoordinator::fault(const EngineStatus & s) const noexcept
{
  return s.phase == EnginePhase::fault || s.stop_cause == EngineStopCause::fault;
}

WholeBodyDecision WholeBodyRollingCoordinator::decide(
  const EngineStatus & upper, const EngineStatus & base) noexcept
{
  const auto side = [](bool u, bool b) {
    return u ? (b ? StopSide::both : StopSide::upper) : StopSide::base;
  };
  if (fault(upper) || fault(base)) {
    return {
      !stop_latched_, !stop_latched_, WholeBodyOutcome::fault,
      stop_latched_ ? first_stop_side_ : side(fault(upper), fault(base))};
  }
  if (stop_latched_) {
    return {false, false, outcome_, first_stop_side_};
  }
  // A held, uninvolved engine retains its previous stop reason for diagnostics.
  // Faults above and any new braking transition still inhibit both engines.
  const bool upper_stop =
    protected_stop(upper) && (upper_installed_ || upper.phase != EnginePhase::holding);
  const bool base_stop =
    protected_stop(base) && (base_installed_ || base.phase != EnginePhase::holding);
  if (upper_stop || base_stop) {
    return {true, true, WholeBodyOutcome::protected_stop, side(upper_stop, base_stop)};
  }
  if (
    (!upper_installed_ || normal_completion(upper)) &&
    (!base_installed_ || normal_completion(base)) && (upper_installed_ || base_installed_)) {
    return {false, false, WholeBodyOutcome::completed};
  }
  return {false, false, outcome_};
}
}  // namespace ctrl_whole_body_rolling
