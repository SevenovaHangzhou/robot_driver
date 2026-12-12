#ifndef CTRL_SWERVE__CHASSIS_TRAJECTORY_TRANSPORT_HPP_
#define CTRL_SWERVE__CHASSIS_TRAJECTORY_TRANSPORT_HPP_

#include <mutex>
#include <optional>
#include "ctrl_swerve/chassis_trajectory_admission.hpp"
#include "ctrl_swerve/control_core.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "robot_navigation_interfaces/msg/swerve_trajectory_command.hpp"
#include "robot_rt_control_interfaces/msg/swerve_trajectory_state_v2.hpp"
#include "robot_rt_control_interfaces/msg/swerve_trajectory_configuration_snapshot.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace ctrl_swerve
{
struct ChassisTrajectoryTiming
{
  bool synchronized{false};
  double lead_s{0.0}, margin_s{0.0}, jump_tolerance_s{0.0};
  double stopped_wheel_speed{0.0}, stopped_steering_rate{0.0}, feedback_max_age_s{0.0};
};
class ChassisTrajectoryTransport
{
public:
  using Command = robot_navigation_interfaces::msg::SwerveTrajectoryCommand;
  using State = robot_rt_control_interfaces::msg::SwerveTrajectoryStateV2;
  using Configuration = robot_rt_control_interfaces::msg::SwerveTrajectoryConfigurationSnapshot;
  ChassisTrajectoryTransport(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const CoreConfig & config, const ChassisTrajectoryTiming & timing);
  void activate(const std::array<double,4> & angles, std::int64_t ros_now, std::int64_t steady_now);
  void deactivate();
  const ChassisTrajectoryStateView & step(const rclcpp::Time & time, std::int64_t steady_now,
    bool healthy, const ModuleFeedbackArray & feedback, const std::array<double,4> & rates);
  void publish(const rclcpp::Time & time, const ChassisTrajectoryStateView & view,
    const ModuleFeedbackArray & feedback, const std::array<double,4> & rates);
private:
  void accept(const Command & command);
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  CoreConfig core_config_;
  ChassisTrajectoryTiming timing_;
  ChassisAdmissionConfig admission_config_{};
  ChassisTrajectoryExecutor executor_;
  std::optional<ChassisTrajectoryAdmission> admission_;
  ChassisTrajectoryRequest request_{};
  Configuration configuration_{};
  ChassisSession session_seed_{};
  std::uint64_t activation_{0U}, state_sequence_{0U};
  std::int64_t clock_baseline_ns_{0};
  std::atomic<bool> active_{false}, clock_valid_{false}, measured_stopped_{false};

public:
  struct Decision
  {
    ChassisSession session{};
    std::uint64_t epoch{0U}, sequence{0U}, consumed{0U}, consumed_epoch{0U}, generation{0U};
    AdmissionResult result{};
  };
  static void fill_receipt(State & message, const Decision & decision,
    const ChassisTrajectoryStateView & view) noexcept;

private:
  infra_triple_buffer::TripleBuffer<Decision> decisions_{};
  Decision decision_{};
  std::mutex command_mutex_;
  rclcpp::Subscription<Command>::SharedPtr subscription_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
  rclcpp::Publisher<Configuration>::SharedPtr configuration_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> realtime_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> joints_;
};
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__CHASSIS_TRAJECTORY_TRANSPORT_HPP_
