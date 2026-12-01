#ifndef CTRL_SWERVE__TRAJECTORY_TRANSPORT_HPP_
#define CTRL_SWERVE__TRAJECTORY_TRANSPORT_HPP_

#include <atomic>
#include <mutex>
#include <memory>
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "robot_navigation_interfaces/msg/swerve_trajectory_command.hpp"
#include "robot_rt_control_interfaces/msg/swerve_trajectory_state.hpp"
#include "ctrl_swerve/control_core.hpp"
#include "ctrl_swerve/trajectory_executor.hpp"

namespace ctrl_swerve
{
struct TrajectoryTiming
{
  bool clock_synchronized{false};
  double clock_error_bound_s{0.0}, minimum_lead_s{0.0}, clock_jump_tolerance_s{0.0};
  double stopped_steering_rate{0.0}, stopped_wheel_speed{0.0}, feedback_max_age_s{0.0};
};

class TrajectoryTransport
{
public:
  using Command = robot_navigation_interfaces::msg::SwerveTrajectoryCommand;
  using State = robot_rt_control_interfaces::msg::SwerveTrajectoryState;
  TrajectoryTransport(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const CoreConfig & config,
    const TrajectoryTiming & timing);
  ~TrajectoryTransport();
  void activate(const std::array<double, 4> & angles);
  void deactivate();
  const coordinated::ExecutorState & step(
    std::int64_t steady_ns, std::int64_t ros_ns, bool healthy,
    const ModuleFeedbackArray & feedback, const std::array<double, 4> & observed_rates) noexcept;
  void publish(
    const rclcpp::Time & stamp, double dt, const ModuleFeedbackArray & feedback,
    const std::array<double, 4> & observed_rates, bool healthy);
private:
  struct Receipt
  {
    unique_identifier_msgs::msg::UUID session{};
    std::uint64_t epoch{0}, sequence{0}, consumed{0};
    std::uint8_t result{State::RESULT_NONE}, reason{State::REASON_NONE};
  };
  void accept(const Command & command);
  void reject(const Command & command, coordinated::RejectReason reason);
  bool measured_stopped(
    const ModuleFeedbackArray & feedback, const std::array<double, 4> & observed_rates) const noexcept;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  CoreConfig config_;
  TrajectoryTiming timing_;
  coordinated::Geometry geometry_{};
  coordinated::Limits limits_{};
  std::unique_ptr<coordinated::TrajectoryExecutor> executor_;
  rclcpp::Subscription<Command>::SharedPtr subscription_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> realtime_publisher_;
  State base_state_{};
  coordinated::ExecutorState snapshot_{};
  std::mutex command_mutex_;
  realtime_tools::RealtimeBuffer<Receipt> receipt_;
  std::atomic<bool> command_ready_{false};
  std::atomic<std::uint64_t> published_epoch_{0};
  std::atomic<bool> enabled_{false}, clock_valid_{false};
  std::uint64_t received_epoch_{0}, received_sequence_{0};
  std::int64_t previous_steady_ns_{0}, previous_ros_ns_{0};
  std::int64_t clock_baseline_offset_ns_{0};
  std::uint64_t state_sequence_{0};
  double publish_elapsed_s_{0.0};
};
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__TRAJECTORY_TRANSPORT_HPP_
