#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <thread>

namespace ctrl_rolling_trajectory
{
namespace
{

class AdmissionHandoff
{
public:
  explicit AdmissionHandoff(std::atomic_flag & flag) noexcept : flag_(flag)
  {
    while (flag_.test_and_set(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
  }
  ~AdmissionHandoff() noexcept { flag_.clear(std::memory_order_release); }

private:
  std::atomic_flag & flag_;
};

std::uint8_t commitResult(RejectCode code) noexcept
{
  using State = robot_rt_control_interfaces::msg::RollingJointControlState;
  switch (code) {
    case RejectCode::kNone:
      return State::ACCEPTED;
    case RejectCode::kLateReplace:
      return State::LATE_REPLACE;
    case RejectCode::kInsufficientHorizon:
    case RejectCode::kHorizonExceeded:
      return State::HORIZON_EXCEEDED;
    default:
      return State::NOT_ACCEPTING;
  }
}

}  // namespace

void RollingTrajectoryController::stopQueuedWorker() noexcept
{
  queued_shutdown_.store(true, std::memory_order_release);
  queued_wake_.notify_one();
  if (queued_worker_.joinable()) {
    queued_worker_.join();
  }
}

void RollingTrajectoryController::queuedWorkerLoop() noexcept
{
  try {
    const auto period =
      std::chrono::nanoseconds(runtime_configuration_.queued_source_worker_period_ns);
    while (!queued_shutdown_.load(std::memory_order_acquire)) {
      {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        synchronizeQueuedLifecycle();
        if (active_.load(std::memory_order_acquire)) {
          processQueuedInput();
        }
      }
      if (runtime_configuration_.queued_source_async) {
        (void)queued_source_->step(
          {runtime_configuration_.queued_source_samples_per_cycle,
           runtime_configuration_.queued_source_work_units_per_cycle});
      }
      {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (active_.load(std::memory_order_acquire) && queued_pending_) {
          finishQueuedCandidate();
        }
        queued_source_->collect();
      }
      std::unique_lock<std::mutex> wait_lock(queued_wake_mutex_);
      queued_wake_.wait_for(
        wait_lock, period, [this]() { return queued_shutdown_.load(std::memory_order_acquire); });
    }
  } catch (...) {
    queued_worker_failed_.store(true, std::memory_order_release);
    stop_requested_.store(true, std::memory_order_release);
    // No exception crosses a worker thread. A currently accepted source is stopped by
    // the independent RT StopTrajectory; an uncommitted candidate is never acknowledged.
    try {
      std::lock_guard<std::mutex> lock(callback_mutex_);
      if (queued_pending_) {
        admission_failure_ = "queued_worker_failed";
        completeQueuedInput(*queued_pending_, StateMessage::NOT_ACCEPTING);
        queued_pending_.reset();
        queued_candidate_.reset();
      }
    } catch (...) {
      // A diagnostics transport failure cannot prevent the RT stop request above.
    }
  }
}

void RollingTrajectoryController::processQueuedInput()
{
  synchronizeQueuedLifecycle();
  if (queued_overflow_) {
    queued_source_->cancelCandidate();
    queued_pending_.reset();
    queued_candidate_.reset();
    auto overflow = std::move(queued_overflow_);
    std::uint8_t result = StateMessage::NOT_ACCEPTING;
    if (overflow->epoch != activation_epoch_) {
      result = StateMessage::WRONG_EPOCH;
    } else if (overflow->sequence <= epoch_sequence_) {
      result = StateMessage::STALE_SEQUENCE;
    } else {
      epoch_sequence_ = overflow->sequence;
    }
    admission_failure_ = "queued_input_overflow";
    batch_rejection_ = BufferRejection{};
    completeQueuedInput(*overflow, result);
  }
  if (queued_pending_ || queued_input_count_ == 0U) {
    return;
  }
  queued_pending_ = std::move(queued_inputs_[queued_input_read_]);
  queued_input_read_ = (queued_input_read_ + 1U) % queued_inputs_.size();
  --queued_input_count_;
  queued_input_point_count_ -= queued_pending_->points.size();
  batch_rejection_ = BufferRejection{};
  admission_failure_ = "none";
  std::vector<PointView> point_views{};
  const auto result = admitBatch(*queued_pending_, point_views);
  if (result != kAdmissionPending) {
    completeQueuedInput(*queued_pending_, result);
    queued_pending_.reset();
    queued_candidate_.reset();
  }
}

void RollingTrajectoryController::finishQueuedCandidate()
{
  if (queued_callback_epoch_ != queued_lifecycle_epoch_.load(std::memory_order_acquire)) {
    synchronizeQueuedLifecycle();
    return;
  }
  const auto reject = [this](std::uint8_t result, const char * reason) {
    admission_failure_ = reason;
    queued_source_->cancelCandidate();
    completeQueuedInput(*queued_pending_, result);
    queued_pending_.reset();
    queued_candidate_.reset();
  };
  if (
    !queued_candidate_ ||
    queued_candidate_epoch_ != session_epoch_.load(std::memory_order_acquire)) {
    reject(StateMessage::NOT_ACCEPTING, "queued_epoch_changed");
    return;
  }
  const auto status = queued_source_->candidateStatus();
  if (!status.exists || status.error) {
    reject(StateMessage::NOT_ACCEPTING, "queued_candidate_failed");
    return;
  }
  const auto now_ros_ns = get_node()->now().nanoseconds();
  const auto replace_ros_ns = rclcpp::Time(queued_pending_->replace_from).nanoseconds();
  if (
    replace_ros_ns - now_ros_ns <
    static_cast<std::int64_t>(runtime_configuration_.replace_lead_ns)) {
    reject(StateMessage::LATE_REPLACE, "queued_prefill_deadline");
    return;
  }
  AdmissionContext context;
  if (!buildAdmissionContext(context, &admission_failure_)) {
    reject(StateMessage::NOT_ACCEPTING, admission_failure_);
    return;
  }
  const auto margin = runtime_configuration_.queued_source_ready_guard_ns;
  const auto period = runtime_configuration_.maximum_controller_period_ns;
  if (
    margin > std::numeric_limits<std::uint64_t>::max() - period ||
    context.execution_time_ns > std::numeric_limits<std::uint64_t>::max() - margin - period) {
    reject(StateMessage::HORIZON_EXCEEDED, "queued_horizon_overflow");
    return;
  }
  const auto target = std::min(status.source_until_ns, context.execution_time_ns + margin + period);
  if (status.ready_until_ns < target && !status.worker_done) {
    return;
  }
  std::uint8_t result;
  {
    AdmissionHandoff handoff(initial_handoff_gate_);
    // Preparing and filling occur without this gate. Only the final, bounded source
    // publication is protected; commit still reads the latest execution fence.
    if (!buildAdmissionContext(context, &admission_failure_)) {
      result = StateMessage::NOT_ACCEPTING;
    } else {
      result = commitResult(buffer_.commit(*queued_candidate_, context));
      if (result == StateMessage::ACCEPTED) {
        if (
          !queued_source_->commitCandidate() ||
          !execution_.publishTrajectory(queued_candidate_epoch_, buffer_.image(), steadyNowNs())) {
          admission_failure_ = "queued_commit_failed";
          stop_requested_.store(true, std::memory_order_release);
          result = StateMessage::NOT_ACCEPTING;
        }
      }
    }
  }
  if (result != StateMessage::ACCEPTED) {
    queued_source_->cancelCandidate();
  }
  completeQueuedInput(*queued_pending_, result);
  queued_pending_.reset();
  queued_candidate_.reset();
}

void RollingTrajectoryController::completeQueuedInput(
  const BatchMessage & message, std::uint8_t result)
{
  if (queued_callback_epoch_ != queued_lifecycle_epoch_.load(std::memory_order_acquire)) return;
  last_sequence_ = message.sequence;
  last_result_ = result;
  if (result != StateMessage::ACCEPTED) {
    publishRejection(message);
  }
}

void RollingTrajectoryController::clearQueuedInputs() noexcept
{
  for (auto & input : queued_inputs_) {
    input.reset();
  }
  queued_input_read_ = 0U;
  queued_input_write_ = 0U;
  queued_input_count_ = 0U;
  queued_input_point_count_ = 0U;
}

void RollingTrajectoryController::synchronizeQueuedLifecycle() noexcept
{
  if (!queued_source_) return;
  const auto epoch = queued_lifecycle_epoch_.load(std::memory_order_acquire);
  if (epoch == queued_callback_epoch_) return;
  // RT has ended the old cycle before publishing this epoch. A reactivated RT
  // owner remains on its held command until this epoch is ready, so no old slot
  // can be sampled while admission retires it. All payload destruction is here.
  queued_source_->retireAll(true);
  clearQueuedInputs();
  queued_received_sequence_ = 0U;
  queued_overflow_.reset();
  queued_pending_.reset();
  queued_candidate_.reset();
  buffer_.clear();
  epoch_sequence_ = 0U;
  last_sequence_ = 0U;
  last_result_ = StateMessage::ACCEPTED;
  previous_stop_reason_ = StateMessage::STOP_NONE;
  session_origin_ns_ = 0;
  prime_start_ns_.store(0, std::memory_order_release);
  session_epoch_.store(execution_.sessionEpoch(), std::memory_order_release);
  const auto publication = execution_.latestPublicationSequence();
  session_publication_floor_.store(
    publication == std::numeric_limits<std::uint64_t>::max() ? publication : publication + 1U,
    std::memory_order_release);
  stop_requested_.store(false, std::memory_order_release);
  if (!runtime_configuration_.queued_source_async) {
    // Before ready is published, the synchronous producer is quiescent on RT.
    (void)queued_source_->step({0U, 4U});
    queued_source_->collect();
  }
  queued_callback_epoch_ = epoch;
  queued_ready_epoch_.store(epoch, std::memory_order_release);
}

bool RollingTrajectoryController::sampleQueued(
  void * context, const TrajectoryImage & image, std::uint64_t time_ns,
  MonotonicTrajectoryCursor & cursor, JointPoint & desired) noexcept
{
  auto & controller = *static_cast<RollingTrajectoryController *>(context);
  return RollingQueuedSource::sample(
    controller.queued_source_.get(), image, time_ns, cursor, desired);
}

StopReason RollingTrajectoryController::queuedReadiness(
  void * context, std::uint64_t execution_ns) noexcept
{
  const auto & controller = *static_cast<RollingTrajectoryController *>(context);
  if (controller.queued_worker_failed_.load(std::memory_order_acquire)) {
    return StopReason::kInternalInvariant;
  }
  const auto status = controller.queued_source_->activeStatus();
  if (!status.exists || status.error) {
    return StopReason::kInternalInvariant;
  }
  if (status.worker_done && status.ready_until_ns >= status.source_until_ns) {
    return StopReason::kNone;
  }
  if (
    status.ready_until_ns < execution_ns ||
    status.ready_until_ns - execution_ns <=
      controller.runtime_configuration_.queued_source_ready_guard_ns) {
    return StopReason::kLowWater;
  }
  return StopReason::kNone;
}

}  // namespace ctrl_rolling_trajectory
