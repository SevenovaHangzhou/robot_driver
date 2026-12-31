#ifndef CTRL_SWERVE__SWERVE_CONTROLLER_HPP_
#define CTRL_SWERVE__SWERVE_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "ctrl_soft_stop/soft_stop_follower.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "ctrl_swerve/chassis_trajectory_transport.hpp"
#include "ctrl_swerve/control_core.hpp"
#include "ctrl_swerve/odometry_covariance.hpp"
#include "ctrl_swerve/navigation_feedback.hpp"
#include "ctrl_swerve/steering_velocity_observer.hpp"

namespace ctrl_swerve
{
class ChassisFeedbackCadence
{
public:
  bool due(std::int64_t dt_ns) noexcept
  {
    if (dt_ns <= 0) {
      return false;
    }
    constexpr std::int64_t interval_ns = 10'000'000;
    elapsed_ns_ += dt_ns % interval_ns;
    const bool publish = dt_ns >= interval_ns || elapsed_ns_ >= interval_ns;
    elapsed_ns_ %= interval_ns;
    return publish;
  }

private:
  std::int64_t elapsed_ns_{0};
};

class SwerveController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Command
  {
    ChassisSpeeds speeds{};
    int64_t received_ns{0};
    uint64_t generation{0};
    bool valid{false};
  };
  struct ImuSample
  {
    YawSample yaw{};
    int64_t received_ns{0};
    uint64_t generation{0};
    bool valid{false};
  };
  struct RotationRequest
  {
    int64_t received_ns{0};
    uint64_t generation{0};
    bool requested{false};
  };
  static int64_t steady_now() noexcept;
  ModuleFeedbackArray read_feedback() const;
  void reset_steering_observations() noexcept;
  void observe_steering(
    const ModuleFeedbackArray & feedback, const rclcpp::Time & stamp, int64_t now, bool valid);
  [[nodiscard]] bool write_output(const ControlOutput & output);
  void stop_outputs();
  // received_system_ns: DDS reception time; samples received before the current activation are
  // stale (subscriptions now outlive activations, ELECTRI-276).
  void accept_command(const geometry_msgs::msg::Twist & message, int64_t received_system_ns);
  void accept_imu(const sensor_msgs::msg::Imu & message, int64_t received_system_ns);
  void accept_rotation(bool requested, int64_t received_system_ns);
  void create_subscriptions();
  void declare_trajectory_parameters();
  void configure_trajectory();
  void activate_trajectory(const ModuleFeedbackArray & feedback);
  controller_interface::return_type update_trajectory(
    const rclcpp::Time & time, const rclcpp::Duration & period);
  std::unique_ptr<ChassisTrajectoryTransport> trajectory_transport_;
  std::unique_ptr<ctrl_soft_stop::SoftStopFollower> soft_stop_;
  // Velocity mode: cmd_vel carries no epoch, so after a soft stop its stream must first pause or
  // send zero before it can move the chassis again.
  bool velocity_blocked_{false};
  ChassisFeedbackCadence feedback_cadence_{};
  void publish_odometry(const rclcpp::Time & time);
  void publish_diagnostics();

  // Robot-model joint q -> chassis-plane steering heading (bound from the chassis renderer).
  std::array<double, 4> steering_to_yaw_sign_{{1.0, 1.0, 1.0, 1.0}};
  // Model-joint positions last successfully written to the steering command interfaces.
  std::array<double, 4> last_steering_commands_{};
  CoreConfig config_;
  std::unique_ptr<ControlCore> core_;
  std::vector<std::string> command_names_, state_names_;
  std::vector<hardware_interface::LoanedCommandInterface *> commands_;
  std::vector<hardware_interface::LoanedStateInterface *> states_;
  std::array<OdometryCovariances, 8> covariances_{};
  realtime_tools::RealtimeBuffer<Command> command_buffer_;
  realtime_tools::RealtimeBuffer<ImuSample> imu_buffer_;
  realtime_tools::RealtimeBuffer<RotationRequest> rotation_buffer_;
  std::unique_ptr<NavigationFeedback> navigation_feedback_;
  std::array<SteeringVelocityObserver, 4> steering_observers_{};
  std::array<double, 4> observed_steering_rates_{};
  int64_t last_observation_stamp_ns_{0};
  std::atomic_bool active_{false}, ready_{false};
  std::atomic<ControlStatus> status_{ControlStatus::inactive};
  // Motion fault: latched until deactivation; ready for ordered disable once wheels stopped.
  void track_fault(ControlStatus status, const ModuleFeedbackArray & feedback, int64_t now);
  std::atomic_bool fault_latched_{false}, fault_stop_ready_{false};
  int64_t fault_since_ns_{0}, wheels_stopped_since_ns_{0};
  // First latched fault, for diagnostics: status and per-module feedback reasons
  // (4 bits per module: 1 stale, 2 not enabled/mode, 4 encoder vs motor > limit, 8 non-finite).
  std::atomic<int> fault_status_code_{-1};
  std::atomic<uint32_t> fault_module_bits_{0U};
  std::atomic<int32_t> fault_max_difference_mdeg_{0};
  // Largest |measurement - steering target| at the latch (motor and external encoder), mdeg.
  std::atomic<int32_t> fault_target_deviation_mdeg_{0};
  std::atomic<int> fault_target_module_{0};
  double fault_stop_speed_{0.01}, fault_stop_hold_{0.05}, fault_stop_timeout_{2.0};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fault_stop_publisher_;
  rclcpp::TimerBase::SharedPtr fault_stop_timer_;
  std::atomic<unsigned int> slipping_mask_{0U};
  std::mutex lifecycle_mutex_;
  // Operator-tunable steering motion (user 2026-10-18): checked against hard limits on set,
  // applied at the next activation (the console only changes them while disabled). The new core
  // is built in the non-RT parameter callback; on_activate (RT thread) only swaps pointers.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr steering_parameter_callback_;
  [[nodiscard]] std::string stage_steering_motion(const std::vector<rclcpp::Parameter> & changes);
  std::mutex staging_mutex_;
  bool staging_configured_{false};
  CoreConfig staged_config_;
  std::unique_ptr<ControlCore> staged_core_, retired_core_;
  uint64_t generation_{0};
  int64_t accept_after_system_ns_{0};
  int64_t block_before_ns_{0};
  double feedback_timeout_{0.0};
  double imu_timeout_{0.0}, max_imu_yaw_step_{0.0}, quaternion_tolerance_{0.0};
  bool imu_enabled_{false};
  // drive_mode (configure-time): align_first stops the wheels until all four modules align.
  bool align_first_{false};
  std::string imu_frame_;
  ControlOutput last_output_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rotation_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> realtime_odometry_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__SWERVE_CONTROLLER_HPP_
