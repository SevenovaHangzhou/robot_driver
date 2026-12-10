#include "ctrl_rolling_trajectory/rolling_trajectory_controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

#include "pluginlib/class_list_macros.hpp"

namespace ctrl_rolling_trajectory
{

namespace
{

class OptionalRtFlagGuard
{
public:
  OptionalRtFlagGuard(std::atomic_flag & flag, bool required) noexcept
  : flag_(flag),
    required_(required),
    owns_(!required || !flag_.test_and_set(std::memory_order_acquire))
  {
  }

  ~OptionalRtFlagGuard() noexcept
  {
    if (required_ && owns_) {
      flag_.clear(std::memory_order_release);
    }
  }

  OptionalRtFlagGuard(const OptionalRtFlagGuard &) = delete;
  OptionalRtFlagGuard & operator=(const OptionalRtFlagGuard &) = delete;

  [[nodiscard]] bool mayProceed() const noexcept { return owns_; }

private:
  std::atomic_flag & flag_;
  bool required_{false};
  bool owns_{false};
};

class QueuedCycleEnd
{
public:
  explicit QueuedCycleEnd(RollingQueuedSource * source) noexcept : source_(source) {}
  ~QueuedCycleEnd() noexcept
  {
    if (source_) source_->endRtCycle();
  }

private:
  RollingQueuedSource * source_;
};

}  // namespace

RollingTrajectoryController::~RollingTrajectoryController()
{
  active_.store(false, std::memory_order_release);
  stopQueuedWorker();
}

controller_interface::InterfaceConfiguration
RollingTrajectoryController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  configuration.names.reserve(kAxisCount);
  for (const std::string & joint : runtime_configuration_.joints) {
    configuration.names.emplace_back(joint + "/position");
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
RollingTrajectoryController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  configuration.names.reserve(kAxisCount + 1U);
  for (const std::string & joint : runtime_configuration_.joints) {
    configuration.names.emplace_back(joint + "/position");
  }
  configuration.names.emplace_back(runtime_configuration_.feedback_age_state_interface);
  return configuration;
}

controller_interface::CallbackReturn RollingTrajectoryController::on_activate(
  const rclcpp_lifecycle::State &)
{
  active_.store(false, std::memory_order_release);
  if (queued_worker_failed_.load(std::memory_order_acquire)) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Queued Rolling worker failed; cleanup/configure is required");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (
    !configured_ || command_interfaces_.size() != kAxisCount ||
    state_interfaces_.size() != kAxisCount + 1U) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Rolling controller requires 15 position command/state pairs and feedback age");
    return controller_interface::CallbackReturn::ERROR;
  }
  JointPoint held;
  std::array<double, kAxisCount> actual_positions{};
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (
      command_interfaces_[axis].get_prefix_name() != runtime_configuration_.joints[axis] ||
      command_interfaces_[axis].get_interface_name() != "position" ||
      state_interfaces_[axis].get_prefix_name() != runtime_configuration_.joints[axis] ||
      state_interfaces_[axis].get_interface_name() != "position") {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Unexpected position interface order at axis %zu", axis);
      return controller_interface::CallbackReturn::ERROR;
    }
    held.positions[axis] = command_interfaces_[axis].get_value();
    actual_positions[axis] = state_interfaces_[axis].get_value();
  }
  const std::string_view age_name(runtime_configuration_.feedback_age_state_interface);
  const auto separator = age_name.rfind('/');
  if (
    separator == std::string_view::npos ||
    age_name.substr(0, separator) != state_interfaces_[kAxisCount].get_prefix_name() ||
    age_name.substr(separator + 1) != state_interfaces_[kAxisCount].get_interface_name()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Missing shared feedback-age state interface");
    return controller_interface::CallbackReturn::ERROR;
  }
  std::unique_lock<std::mutex> lock(callback_mutex_, std::defer_lock);
  if (!queued_source_) lock.lock();
  if (
    activation_epoch_ == std::numeric_limits<std::uint32_t>::max() ||
    !execution_.activate(held, actual_positions, runtime_configuration_.takeover_tolerances)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Unsafe rolling-controller takeover or exhausted epoch");
    return controller_interface::CallbackReturn::ERROR;
  }
  ++activation_epoch_;
  if (!queued_source_) {
    buffer_.clear();
    epoch_sequence_ = 0U;
    last_sequence_ = 0U;
    last_result_ = StateMessage::ACCEPTED;
    previous_stop_reason_ = StateMessage::STOP_NONE;
    session_origin_ns_ = 0;
  }
  stop_requested_.store(false, std::memory_order_release);
  prime_start_ns_.store(0, std::memory_order_release);
  session_epoch_.store(execution_.sessionEpoch(), std::memory_order_release);
  session_publication_floor_.store(1U, std::memory_order_release);
  if (!queued_source_) initial_handoff_gate_.clear(std::memory_order_release);
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    observed_positions_[axis].store(actual_positions[axis], std::memory_order_release);
  }
  observed_feedback_age_ms_.store(
    state_interfaces_[kAxisCount].get_value(), std::memory_order_release);
  if (queued_source_) {
    queued_source_->setRtSession(execution_.sessionEpoch());
  }
  publishRtStateView();
  if (!queued_source_) {
    state_publisher_->on_activate();
    rejection_publisher_->on_activate();
  } else {
    queued_lifecycle_epoch_.fetch_add(1U, std::memory_order_release);
  }
  active_.store(true, std::memory_order_release);
  queued_wake_.notify_one();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RollingTrajectoryController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  if (queued_source_) {
    active_.store(false, std::memory_order_release);
    execution_.deactivate();
    stop_requested_.store(false, std::memory_order_release);
    session_epoch_.store(execution_.sessionEpoch(), std::memory_order_release);
    queued_source_->setRtSession(0U);
    queued_source_->endRtCycle();
    publishRtStateView();
    queued_lifecycle_epoch_.fetch_add(1U, std::memory_order_release);
    queued_wake_.notify_one();
    return controller_interface::CallbackReturn::SUCCESS;
  }
  {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    active_.store(false, std::memory_order_release);
    buffer_.clear();
    stop_requested_.store(false, std::memory_order_release);
    execution_.deactivate();
    session_epoch_.store(execution_.sessionEpoch(), std::memory_order_release);
    publishRtStateView();
  }
  (void)publishPublicState();
  std::lock_guard<std::mutex> publish_lock(state_publish_mutex_);
  if (state_publisher_ && state_publisher_->is_activated()) {
    state_publisher_->on_deactivate();
  }
  if (rejection_publisher_ && rejection_publisher_->is_activated()) {
    rejection_publisher_->on_deactivate();
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RollingTrajectoryController::releaseLifecycleResources()
{
  (void)on_deactivate(rclcpp_lifecycle::State{});
  stopQueuedWorker();
  std::scoped_lock lock(callback_mutex_, state_publish_mutex_);
  if (queued_source_) synchronizeQueuedLifecycle();
  if (state_publisher_ && state_publisher_->is_activated()) state_publisher_->on_deactivate();
  if (rejection_publisher_ && rejection_publisher_->is_activated())
    rejection_publisher_->on_deactivate();
  if (state_timer_) {
    state_timer_->cancel();
  }
  state_timer_.reset();
  batch_subscription_.reset();
  query_state_service_.reset();
  state_publisher_.reset();
  rejection_publisher_.reset();
  // controller_manager calls node.shutdown() before executor.remove_node().
  // Keep the registered group alive until the executor detaches this node;
  // dropping it here leaves an expired group in Humble's executor registry.
  // Reconfiguration reuses the same empty group, so lifecycle cycles stay bounded.
  configured_ = false;
  parameters_frozen_.store(false, std::memory_order_release);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RollingTrajectoryController::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  return releaseLifecycleResources();
}

controller_interface::CallbackReturn RollingTrajectoryController::on_error(
  const rclcpp_lifecycle::State &)
{
  return releaseLifecycleResources();
}

controller_interface::CallbackReturn RollingTrajectoryController::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  return releaseLifecycleResources();
}

SessionState RollingTrajectoryController::sessionState() const noexcept
{
  // A non-RT request may be acknowledged before the execution owner observes it.
  if (session_epoch_.load(std::memory_order_acquire) != execution_.sessionEpoch()) {
    return SessionState::kPriming;
  }
  return execution_.state();
}

controller_interface::return_type RollingTrajectoryController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!active_.load(std::memory_order_acquire)) {
    return controller_interface::return_type::OK;
  }
  QueuedCycleEnd queued_cycle(queued_source_.get());
  if (
    queued_source_ && queued_ready_epoch_.load(std::memory_order_acquire) !=
                        queued_lifecycle_epoch_.load(std::memory_order_acquire)) {
    return writeRtDesired() ? controller_interface::return_type::OK
                            : controller_interface::return_type::ERROR;
  }
  if (queued_source_ && !runtime_configuration_.queued_source_async) {
    (void)queued_source_->step(
      {runtime_configuration_.queued_source_samples_per_cycle,
       runtime_configuration_.queued_source_work_units_per_cycle});
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    observed_positions_[axis].store(state_interfaces_[axis].get_value(), std::memory_order_release);
  }
  observed_feedback_age_ms_.store(
    state_interfaces_[kAxisCount].get_value(), std::memory_order_release);

  const auto state = sessionState();
  const bool initial_handoff =
    (state != SessionState::kRunning && state != SessionState::kStopping) ||
    execution_.executionTime() == 0U;
  OptionalRtFlagGuard handoff(initial_handoff_gate_, initial_handoff);
  if (!handoff.mayProceed()) {
    // A non-RT initial admission owns the handoff. Hold without blocking or publishing a
    // mixed epoch. The core itself is never reset from that callback.
    return writeRtDesired() ? controller_interface::return_type::OK
                            : controller_interface::return_type::ERROR;
  }

  bool coherent = false;
  constexpr std::size_t kMaximumEpochReadAttempts = 3U;
  for (std::size_t attempt = 0U; attempt < kMaximumEpochReadAttempts; ++attempt) {
    const auto epoch = session_epoch_.load(std::memory_order_acquire);
    if (epoch != execution_.sessionEpoch() && !resetRtEpoch(epoch)) {
      return controller_interface::return_type::ERROR;
    }
    if (epoch == session_epoch_.load(std::memory_order_acquire)) {
      coherent = true;
      break;
    }
  }
  if (!coherent) {
    return writeRtDesired() ? controller_interface::return_type::OK
                            : controller_interface::return_type::ERROR;
  }
  const auto requested_stop = stop_requested_.exchange(false, std::memory_order_acq_rel)
                                ? StopReason::kInternalInvariant
                                : StopReason::kNone;
  const bool advanced =
    execution_.tick(time.nanoseconds(), steadyNowNs(), period.nanoseconds(), requested_stop);
  const bool written = advanced && writeRtDesired();
  publishRtStateView();
  return written ? controller_interface::return_type::OK : controller_interface::return_type::ERROR;
}

bool RollingTrajectoryController::resetRtEpoch(std::uint64_t epoch) noexcept
{
  if (!execution_.startSession(
        epoch, session_publication_floor_.load(std::memory_order_acquire),
        prime_start_ns_.load(std::memory_order_acquire))) {
    return false;
  }
  if (queued_source_) {
    queued_source_->setRtSession(epoch);
  }
  return true;
}

bool RollingTrajectoryController::writeRtDesired() noexcept
{
  const auto & desired = execution_.desired();
  if (!execution_.desiredIsValid(desired)) {
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    command_interfaces_[axis].set_value(desired.positions[axis]);
  }
  return true;
}

void RollingTrajectoryController::publishRtStateView() noexcept
{
  execution_.publishState(steadyNowNs());
}

std::uint64_t RollingTrajectoryController::steadyNowNs() noexcept
{
  const auto elapsed = std::chrono::steady_clock::now().time_since_epoch();
  const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
  return nanoseconds < 0 ? 0U : static_cast<std::uint64_t>(nanoseconds);
}

bool RollingTrajectoryController::elapsedExceeds(
  std::uint64_t now_ns, std::uint64_t start_ns, std::uint64_t limit_ns) noexcept
{
  return now_ns < start_ns || now_ns - start_ns > limit_ns;
}

}  // namespace ctrl_rolling_trajectory

PLUGINLIB_EXPORT_CLASS(
  ctrl_rolling_trajectory::RollingTrajectoryController, controller_interface::ControllerInterface)
