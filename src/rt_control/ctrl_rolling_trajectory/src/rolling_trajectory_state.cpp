#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"

#include <algorithm>
#include <cstdint>

#include "hw_semantic_components/feedback_age.hpp"

namespace ctrl_rolling_trajectory
{

void RollingTrajectoryController::queryHeldState(
  const QueryState::Request & request, QueryState::Response & response)
{
  std::lock_guard<std::mutex> lock(callback_mutex_);
  synchronizeQueuedLifecycle();
  response = QueryState::Response{};
  response.message = "current stationary command unavailable";
  if (request.time.sec != 0 || request.time.nanosec != 0U) {
    response.message = "only time zero (current stationary command) is supported";
    return;
  }
  const auto & view = readRtStateView();
  const auto live_state = sessionState();
  const bool empty_priming =
    live_state == SessionState::kPriming && buffer_.image().point_count == 0U;
  if (
    !active_.load(std::memory_order_acquire) ||
    view.session_epoch != session_epoch_.load(std::memory_order_acquire) ||
    view.session_state != live_state ||
    elapsedExceeds(
      steadyNowNs(), view.published_at_ns, runtime_configuration_.maximum_controller_period_ns) ||
    !execution_.desiredIsValid(view.desired) ||
    (view.session_state != SessionState::kNone && view.session_state != SessionState::kHolding &&
     !(view.session_state == SessionState::kPriming && empty_priming)) ||
    !std::all_of(
      view.desired.velocities.begin(), view.desired.velocities.end(),
      [](double value) { return value == 0.0; }) ||
    !hw_semantic_components::feedback_fresh(
      observed_feedback_age_ms_.load(std::memory_order_acquire),
      runtime_configuration_.feedback_age_limit_ms)) {
    return;
  }
  response.name.assign(runtime_configuration_.joints.begin(), runtime_configuration_.joints.end());
  response.position.assign(view.desired.positions.begin(), view.desired.positions.end());
  response.velocity.assign(kAxisCount, 0.0);
  response.acceleration.assign(kAxisCount, 0.0);
  response.success = true;
  response.message = "current stationary command";
}

const RollingTrajectoryController::RtStateView &
RollingTrajectoryController::readRtStateView() noexcept
{
  return execution_.readPublishedState();
}

bool RollingTrajectoryController::buildAdmissionContext(
  AdmissionContext & context, const char ** failure) noexcept
{
  if (
    queued_source_ &&
    (!active_.load(std::memory_order_acquire) ||
     queued_callback_epoch_ != queued_lifecycle_epoch_.load(std::memory_order_acquire))) {
    if (failure) *failure = "queued_lifecycle_changed";
    return false;
  }
  // Admission of the initial window may precede the execution-thread handoff. It is still
  // anchored to the held command and must retain the old protocol's priming semantics.
  if (session_epoch_.load(std::memory_order_acquire) != execution_.sessionEpoch()) {
    context = AdmissionContext{};
    context.priming = true;
    if (failure != nullptr) {
      *failure = "none";
    }
    return true;
  }
  return execution_.readAdmissionContext(steadyNowNs(), context, failure);
}

bool RollingTrajectoryController::buildPublicState(StateMessage & state)
{
  std::lock_guard<std::mutex> lock(callback_mutex_);
  synchronizeQueuedLifecycle();
  const auto & view = readRtStateView();
  // The serialized admission side can acknowledge STARTING before RT observes a new epoch.
  // All execution state and stop reasons otherwise come from one completed RT publication.
  const bool awaiting_rt = view.session_epoch != session_epoch_.load(std::memory_order_acquire);
  const auto session_state = awaiting_rt ? SessionState::kPriming : view.session_state;
  const auto stop_reason = awaiting_rt ? StopReason::kNone : view.stop_reason;
  // A session is primed before its first batch is checked; until a batch is accepted it has
  // no trajectory and the previous trajectory's stop reason still applies.
  const bool trajectory_pending =
    session_state == SessionState::kPriming && buffer_.image().point_count == 0U;
  state = StateMessage{};
  state.epoch = activation_epoch_;
  switch (session_state) {
    case SessionState::kPriming:
      state.state = trajectory_pending ? StateMessage::HOLDING : StateMessage::STARTING;
      break;
    case SessionState::kRunning:
      state.state = StateMessage::RUNNING;
      break;
    case SessionState::kStopping:
      state.state = StateMessage::STOPPING;
      break;
    default:
      state.state = StateMessage::HOLDING;
  }
  state.last_sequence = last_sequence_;
  state.last_result = last_result_;
  state.stop_reason = trajectory_pending ? previous_stop_reason_ : publicStopReason(stop_reason);
  return true;
}

std::uint8_t RollingTrajectoryController::publicStopReason(StopReason reason) noexcept
{
  switch (reason) {
    case StopReason::kNone:
      return StateMessage::STOP_NONE;
    case StopReason::kUpdateTimeout:
      return StateMessage::STOP_UPDATE_TIMEOUT;
    case StopReason::kLowWater:
      return StateMessage::STOP_BUFFER_END;
    case StopReason::kPositionGuard:
      return StateMessage::STOP_POSITION_GUARD;
    case StopReason::kControllerDeactivated:
      return StateMessage::STOP_DEACTIVATED;
    case StopReason::kCompleted:
      return StateMessage::STOP_COMPLETED;
    default:
      return StateMessage::STOP_INTERNAL;
  }
}

bool RollingTrajectoryController::publishPublicState()
{
  std::lock_guard<std::mutex> publish_lock(state_publish_mutex_);
  if (!state_publisher_ || !state_publisher_->is_activated()) {
    return false;
  }
  StateMessage state;
  if (!buildPublicState(state)) {
    return false;
  }
  state_publisher_->publish(state);
  return true;
}

}  // namespace ctrl_rolling_trajectory
