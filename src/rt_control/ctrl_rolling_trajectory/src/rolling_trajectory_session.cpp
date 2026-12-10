#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <thread>

#include "hw_semantic_components/feedback_age.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{

using State = robot_rt_control_interfaces::msg::RollingJointControlState;

class BlockingFlagGuard
{
public:
  explicit BlockingFlagGuard(std::atomic_flag & flag) noexcept : flag_(flag)
  {
    while (flag_.test_and_set(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
  }
  ~BlockingFlagGuard() noexcept { flag_.clear(std::memory_order_release); }
  BlockingFlagGuard(const BlockingFlagGuard &) = delete;
  BlockingFlagGuard & operator=(const BlockingFlagGuard &) = delete;

private:
  std::atomic_flag & flag_;
};

std::uint8_t publicResult(RejectCode code) noexcept
{
  switch (code) {
    case RejectCode::kNone:
      return State::ACCEPTED;
    case RejectCode::kLateReplace:
      return State::LATE_REPLACE;
    case RejectCode::kPositionDiscontinuity:
    case RejectCode::kVelocityDiscontinuity:
      return State::SPLICE_MISMATCH;
    case RejectCode::kPositionLimit:
    case RejectCode::kVelocityLimit:
    case RejectCode::kAccelerationLimit:
      return State::LIMIT_EXCEEDED;
    case RejectCode::kNotStoppingViable:
      return State::NOT_STOPPABLE;
    case RejectCode::kCapacityExceeded:
    case RejectCode::kInsufficientHorizon:
    case RejectCode::kHorizonExceeded:
      return State::HORIZON_EXCEEDED;
    case RejectCode::kSessionNotAccepting:
      return State::NOT_ACCEPTING;
    case RejectCode::kFinalNotAtRest:
      return State::FINAL_NOT_AT_REST;
    default:
      return State::INVALID_BATCH;
  }
}

}  // namespace

void RollingTrajectoryController::handleBatch(const BatchMessage::SharedPtr message)
{
  if (!message) {
    return;
  }
  if (runtime_configuration_.queued_source_enabled) {
    {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      synchronizeQueuedLifecycle();
      if (!active_.load(std::memory_order_acquire)) {
        return;
      }
      if (
        message->points.size() < 2U ||
        message->points.size() > runtime_configuration_.queued_source_input_point_capacity ||
        (runtime_configuration_.buffer_capacity != 0U &&
         message->points.size() > runtime_configuration_.buffer_capacity)) {
        last_sequence_ = message->sequence;
        last_result_ =
          message->epoch != activation_epoch_
            ? State::WRONG_EPOCH
            : (message->sequence <= epoch_sequence_ ? State::STALE_SEQUENCE : State::INVALID_BATCH);
        if (message->epoch == activation_epoch_ && message->sequence > epoch_sequence_)
          epoch_sequence_ = message->sequence;
        admission_failure_ = "input_capacity";
        batch_rejection_ = BufferRejection{};
        publishRejection(*message);
        return;
      }
      if (queued_worker_failed_.load(std::memory_order_acquire)) {
        if (message->epoch != activation_epoch_) {
          last_result_ = State::WRONG_EPOCH;
        } else if (message->sequence <= epoch_sequence_) {
          last_result_ = State::STALE_SEQUENCE;
        } else {
          epoch_sequence_ = message->sequence;
          last_result_ = State::NOT_ACCEPTING;
        }
        last_sequence_ = message->sequence;
        admission_failure_ = "queued_worker_failed";
        batch_rejection_ = BufferRejection{};
        publishRejection(*message);
        return;
      }
      if (
        message->points.size() >
        runtime_configuration_.queued_source_input_point_capacity - queued_input_point_count_) {
        // The overflow marker supersedes unacknowledged input. Already accepted source
        // versions keep running; the worker reports this newest request as NOT_ACCEPTING.
        queued_overflow_ = message;
        clearQueuedInputs();
      } else {
        queued_inputs_[queued_input_write_] = message;
        queued_input_write_ = (queued_input_write_ + 1U) % queued_inputs_.size();
        ++queued_input_count_;
        queued_input_point_count_ += message->points.size();
      }
    }
    queued_wake_.notify_one();
    return;
  }
  std::vector<PointView> point_views{};
  std::unique_lock<std::mutex> lock(callback_mutex_, std::defer_lock);
  {
    BlockingFlagGuard initial_handoff(initial_handoff_gate_);
    lock.lock();
    if (!active_.load(std::memory_order_acquire)) {
      return;
    }
    batch_rejection_ = BufferRejection{};
    admission_failure_ = "none";
    last_result_ = admitBatch(*message, point_views);
    last_sequence_ = message->sequence;
  }
  // Diagnostics must not prolong the RT initial-handoff gate.
  if (last_result_ != State::ACCEPTED) {
    publishRejection(*message);
  }
}

std::uint8_t RollingTrajectoryController::admitBatch(
  const BatchMessage & message, std::vector<PointView> & point_views)
{
  if (message.epoch != activation_epoch_) {
    return State::WRONG_EPOCH;
  }
  if (message.sequence <= epoch_sequence_) {
    return State::STALE_SEQUENCE;
  }
  epoch_sequence_ = message.sequence;
  const std::size_t point_count = message.points.size();
  if (
    point_count < 2U || (runtime_configuration_.buffer_capacity != 0U &&
                         point_count > runtime_configuration_.buffer_capacity)) {
    return State::INVALID_BATCH;
  }
  const auto now_ns = get_node()->now().nanoseconds();
  const auto replace_from_ns = rclcpp::Time(message.replace_from).nanoseconds();
  if (
    replace_from_ns - now_ns < static_cast<std::int64_t>(runtime_configuration_.replace_lead_ns)) {
    return State::LATE_REPLACE;
  }

  const auto state = sessionState();
  std::int64_t offset_ns = 0;
  if (
    state == SessionState::kRunning ||
    (state == SessionState::kPriming && buffer_.image().point_count != 0U)) {
    offset_ns = replace_from_ns - session_origin_ns_;
  } else if (state == SessionState::kStopping || state == SessionState::kTerminated) {
    admission_failure_ = "state_not_running";
    return State::NOT_ACCEPTING;
  } else {
    if (
      replace_from_ns - now_ns > static_cast<std::int64_t>(runtime_configuration_.max_horizon_ns)) {
      return State::HORIZON_EXCEEDED;
    }
    std::uint8_t started;
    if (runtime_configuration_.queued_source_enabled) {
      BlockingFlagGuard handoff(initial_handoff_gate_);
      started = startSession(replace_from_ns);
    } else {
      started = startSession(replace_from_ns);
    }
    if (started != State::ACCEPTED) {
      return started;
    }
  }
  if (offset_ns < 0) {
    return State::LATE_REPLACE;
  }
  try {
    point_views.resize(point_count);
  } catch (...) {
    admission_failure_ = "point_view_allocation";
    return State::NOT_ACCEPTING;
  }
  for (std::size_t index = 0U; index < point_count; ++index) {
    const auto & point = message.points[index];
    const auto time_ns = offset_ns + rclcpp::Duration(point.time_from_start).nanoseconds();
    if (time_ns < 0) {
      return State::INVALID_BATCH;
    }
    point_views[index] = PointView{
      static_cast<std::uint64_t>(time_ns), point.positions.data(), point.positions.size(),
      point.velocities.data(), point.velocities.size()};
  }
  const BatchView batch{
    static_cast<std::uint64_t>(offset_ns), point_views.data(), point_count, message.final};
  TrajectoryImage candidate;
  AdmissionContext context;
  if (!buildAdmissionContext(context, &admission_failure_)) {
    return State::NOT_ACCEPTING;
  }
  const auto candidate_epoch = session_epoch_.load(std::memory_order_acquire);
  auto result = buffer_.prepare(batch, context, candidate, &batch_rejection_);
  if (
    queued_source_ &&
    queued_callback_epoch_ != queued_lifecycle_epoch_.load(std::memory_order_acquire))
    return State::NOT_ACCEPTING;
  if (result == RejectCode::kNone && runtime_configuration_.queued_source_enabled) {
    queued_candidate_epoch_ = candidate_epoch;
    if (!queued_source_->prepareCandidate(
          queued_candidate_epoch_, candidate, context.execution_time_ns)) {
      admission_failure_ = "queued_source_capacity";
      return State::HORIZON_EXCEEDED;
    }
    queued_candidate_ = std::make_unique<TrajectoryImage>(candidate);
    return kAdmissionPending;
  }
  if (result == RejectCode::kNone) {
    // Validation is non-realtime: the mutable boundary may have advanced in the meantime.
    if (!buildAdmissionContext(context, &admission_failure_)) {
      return State::NOT_ACCEPTING;
    }
    result = buffer_.commit(candidate, context);
  }
  if (result != RejectCode::kNone) {
    return publicResult(result);
  }
  if (!execution_.publishTrajectory(
        session_epoch_.load(std::memory_order_acquire), buffer_.image(), steadyNowNs())) {
    stop_requested_.store(true, std::memory_order_release);
    admission_failure_ = "snapshot_publish_failed";
    return State::NOT_ACCEPTING;
  }
  return State::ACCEPTED;
}

std::uint8_t RollingTrajectoryController::startSession(std::int64_t start_ns)
{
  if (!hw_semantic_components::feedback_fresh(
        observed_feedback_age_ms_.load(std::memory_order_acquire),
        runtime_configuration_.feedback_age_limit_ms)) {
    admission_failure_ = "feedback_stale";
    return State::NOT_ACCEPTING;
  }
  // A live transition to HOLDING can precede the final hardware write. Only a completed
  // publication may anchor another session; otherwise admission could splice from the
  // previous cycle's command while execution has already reached the terminal command.
  const auto & reference = readRtStateView();
  const auto execution_state = execution_.state();
  if (
    reference.session_epoch != execution_.sessionEpoch() ||
    reference.session_state != execution_state ||
    (execution_state != SessionState::kNone && execution_state != SessionState::kHolding &&
     !(execution_state == SessionState::kPriming && buffer_.image().point_count == 0U)) ||
    !execution_.desiredIsValid(reference.desired) ||
    !std::all_of(
      reference.desired.velocities.begin(), reference.desired.velocities.end(),
      [](double velocity) { return velocity == 0.0; })) {
    admission_failure_ = "hold_not_published";
    return State::NOT_ACCEPTING;
  }
  JointPoint anchor;
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    const double hold = reference.desired.positions[axis];
    const double actual = observed_positions_[axis].load(std::memory_order_acquire);
    if (
      !std::isfinite(actual) ||
      std::abs(hold - actual) > runtime_configuration_.takeover_tolerances[axis]) {
      admission_failure_ = "takeover_mismatch";
      return State::NOT_ACCEPTING;
    }
    anchor.positions[axis] = hold;
  }
  const auto epoch = session_epoch_.load(std::memory_order_acquire);
  const auto publication = execution_.latestPublicationSequence();
  if (
    epoch == std::numeric_limits<std::uint64_t>::max() ||
    publication == std::numeric_limits<std::uint64_t>::max()) {
    admission_failure_ = "sequence_overflow";
    return State::NOT_ACCEPTING;
  }
  if (!buffer_.reset(anchor)) {
    return State::LIMIT_EXCEEDED;
  }
  const auto stop = execution_.stopReason();
  if (stop != StopReason::kNone) {
    previous_stop_reason_ = publicStopReason(stop);
  }
  session_origin_ns_ = start_ns;
  prime_start_ns_.store(start_ns, std::memory_order_release);
  session_publication_floor_.store(publication + 1U, std::memory_order_release);
  stop_requested_.store(false, std::memory_order_release);
  session_epoch_.store(epoch + 1U, std::memory_order_release);
  return State::ACCEPTED;
}

}  // namespace ctrl_rolling_trajectory
