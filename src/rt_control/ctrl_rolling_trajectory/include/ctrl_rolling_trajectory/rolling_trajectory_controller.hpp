#ifndef CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_CONTROLLER_HPP_
#define CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "control_msgs/srv/query_trajectory_state.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "robot_motion_interfaces/msg/rolling_joint_target_batch.hpp"
#include "robot_rt_control_interfaces/msg/rolling_joint_control_state.hpp"
#include "ctrl_rolling_trajectory/axis_set.hpp"
#include "ctrl_rolling_trajectory/limit_checker.hpp"
#include "ctrl_rolling_trajectory/rolling_buffer.hpp"
#include "ctrl_rolling_trajectory/rolling_execution.hpp"
#include "ctrl_rolling_trajectory/rolling_queued_source.hpp"
#include "ctrl_rolling_trajectory/rolling_types.hpp"
#include "ctrl_rolling_trajectory/session_core.hpp"

namespace ctrl_rolling_trajectory
{

class RollingControllerRtTestPeer;

class RollingTrajectoryController final : public controller_interface::ControllerInterface
{
public:
  ~RollingTrajectoryController() override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  friend class RollingControllerRtTestPeer;

  using BatchMessage = robot_motion_interfaces::msg::RollingJointTargetBatch;
  using StateMessage = robot_rt_control_interfaces::msg::RollingJointControlState;
  using QueryState = control_msgs::srv::QueryTrajectoryState;

  using RtStateView = RollingExecutionView;

  struct RuntimeConfiguration
  {
    std::size_t buffer_capacity{0U};
    std::uint64_t max_horizon_ns{0U};
    std::uint64_t update_timeout_ns{0U};
    std::uint64_t replace_lead_ns{0U};
    std::uint64_t state_publish_period_ns{0U};
    std::uint64_t nominal_controller_period_ns{0U};
    std::uint64_t maximum_controller_period_ns{0U};
    double feedback_age_limit_ms{0.0};
    std::string feedback_age_state_interface{};
    std::array<double, kAxisCount> takeover_tolerances{};
    std::array<double, kAxisCount> splice_position_tolerances{};
    std::array<double, kAxisCount> splice_velocity_tolerances{};
    std::array<double, kAxisCount> stop_deceleration{};
    std::array<double, kAxisCount> stop_jerk{};
    std::array<bool, kAxisCount> stop_lift{};
    std::uint64_t low_water_guard_ns{0U};
    JointNames joints{};
    bool queued_source_enabled{false};
    bool queued_source_async{true};
    std::size_t queued_source_capacity{0U};
    std::size_t queued_source_high_water{0U};
    std::size_t queued_source_samples_per_cycle{0U};
    std::size_t queued_source_work_units_per_cycle{0U};
    std::size_t queued_source_input_point_capacity{0U};
    std::uint64_t queued_source_worker_period_ns{0U};
    std::uint64_t queued_source_ready_guard_ns{0U};
  };

  static constexpr const char * kFeedbackAgeInterface = "ethercat_domain/process_data_age_ms";
  static constexpr std::uint8_t kAdmissionPending = 255U;

  static std::uint64_t steadyNowNs() noexcept;
  static bool elapsedExceeds(
    std::uint64_t now_ns, std::uint64_t start_ns, std::uint64_t limit_ns) noexcept;
  bool loadRuntimeConfiguration(std::string & error);

  void publishRejection(const BatchMessage & message);
  void handleBatch(const BatchMessage::SharedPtr message);
  std::uint8_t admitBatch(const BatchMessage & message, std::vector<PointView> & point_views);
  std::uint8_t startSession(std::int64_t start_ns);
  static std::uint8_t publicStopReason(StopReason reason) noexcept;
  // Consumer calls are serialized by callback_mutex_; lifecycle publication excludes update().
  const RtStateView & readRtStateView() noexcept;
  void publishRtStateView() noexcept;
  void queryHeldState(const QueryState::Request & request, QueryState::Response & response);
  bool buildAdmissionContext(AdmissionContext & context, const char ** failure = nullptr) noexcept;
  bool buildPublicState(StateMessage & state);
  bool publishPublicState();
  bool resetRtEpoch(std::uint64_t epoch) noexcept;
  bool writeRtDesired() noexcept;
  SessionState sessionState() const noexcept;
  controller_interface::CallbackReturn releaseLifecycleResources();
  void queuedWorkerLoop() noexcept;
  void stopQueuedWorker() noexcept;
  void processQueuedInput();
  void finishQueuedCandidate();
  void completeQueuedInput(const BatchMessage &, std::uint8_t result);
  void clearQueuedInputs() noexcept;
  void synchronizeQueuedLifecycle() noexcept;
  static bool sampleQueued(
    void *, const TrajectoryImage &, std::uint64_t, MonotonicTrajectoryCursor &,
    JointPoint &) noexcept;
  static StopReason queuedReadiness(void *, std::uint64_t execution_ns) noexcept;

  // Realtime writers and service readers share these; the doubles must stay lock-free.
  static_assert(std::atomic<double>::is_always_lock_free);
  std::array<std::atomic<double>, kAxisCount> observed_positions_{};
  std::atomic<double> observed_feedback_age_ms_{0.0};
  RuntimeConfiguration runtime_configuration_{};
  RollingBuffer buffer_{};
  BufferRejection batch_rejection_{};
  const char * admission_failure_{"none"};
  RollingExecution execution_{};
  std::unique_ptr<RollingQueuedSource> queued_source_{};
  std::thread queued_worker_{};
  std::atomic_bool queued_shutdown_{false};
  std::atomic_bool queued_worker_failed_{false};
  // Lifecycle owns publication; callback/worker alone own payload reclamation.
  std::atomic<std::uint64_t> queued_lifecycle_epoch_{0U};
  std::atomic<std::uint64_t> queued_ready_epoch_{0U};
  std::uint64_t queued_callback_epoch_{0U};
  std::mutex queued_wake_mutex_{};
  std::condition_variable queued_wake_{};
  // All pending admission state is non-RT and protected by callback_mutex_. An ACK is
  // published only after prefill and a fresh RollingBuffer::commit have succeeded.
  // Message ownership is retained without copying points. Capacity counts total queued
  // trajectory points; at least two points per message bounds the descriptor ring too.
  std::vector<BatchMessage::SharedPtr> queued_inputs_{};
  std::size_t queued_input_point_count_{0U};
  std::size_t queued_input_read_{0U}, queued_input_write_{0U}, queued_input_count_{0U};
  // Ingress freshness is independent of worker progress: a quick rejection must not
  // make an earlier message already in the FIFO stale.
  std::uint64_t queued_received_sequence_{0U};
  BatchMessage::SharedPtr queued_overflow_{};
  BatchMessage::SharedPtr queued_pending_{};
  std::unique_ptr<TrajectoryImage> queued_candidate_{};
  std::uint64_t queued_candidate_epoch_{0U};
  // Public state (R-OUT-07), guarded by callback_mutex_.
  std::atomic<std::uint32_t> activation_epoch_{0U};
  std::uint64_t last_sequence_{0U};
  // Newest sequence processed by admission in this epoch, not the queued ingress floor.
  std::uint64_t epoch_sequence_{0U};
  std::uint8_t last_result_{StateMessage::ACCEPTED};
  // Stop reason of the trajectory before the current session, reported until a batch of the
  // current session is accepted.
  std::uint8_t previous_stop_reason_{StateMessage::STOP_NONE};
  // ROS time of session time 0, guarded by callback_mutex_.
  std::int64_t session_origin_ns_{0};
  std::mutex callback_mutex_{};
  std::mutex state_publish_mutex_{};
  rclcpp::CallbackGroup::SharedPtr callback_group_{};
  rclcpp::Subscription<BatchMessage>::SharedPtr batch_subscription_{};
  rclcpp::Service<QueryState>::SharedPtr query_state_service_{};
  rclcpp_lifecycle::LifecyclePublisher<StateMessage>::SharedPtr state_publisher_{};
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    rejection_publisher_{};
  rclcpp::TimerBase::SharedPtr state_timer_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_{};
  // ROS time at which a priming session starts following its first batch.
  std::atomic<std::int64_t> prime_start_ns_{0};
  std::atomic<std::uint64_t> session_epoch_{0U};
  std::atomic<std::uint64_t> session_publication_floor_{1U};
  std::atomic_flag initial_handoff_gate_ = ATOMIC_FLAG_INIT;
  std::atomic_bool stop_requested_{false};
  bool configured_{false};
  std::atomic_bool parameters_frozen_{false};
  std::atomic_bool active_{false};
};

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__ROLLING_TRAJECTORY_CONTROLLER_HPP_
