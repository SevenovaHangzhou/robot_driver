#ifndef CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_CONTROLLER_HPP_
#define CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_CONTROLLER_HPP_

#include <functional>
#include <mutex>
#include <optional>

#include "control_msgs/srv/query_trajectory_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "ctrl_rolling_trajectory/rolling_trajectory_admission.hpp"
#include "ctrl_swerve/chassis_trajectory_transport.hpp"
#include "ctrl_swerve/steering_velocity_observer.hpp"
#include "ctrl_whole_body_rolling/command_frames.hpp"
#include "ctrl_whole_body_rolling/rolling_authority.hpp"
#include "ctrl_whole_body_rolling/whole_body_rolling_execution.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "robot_motion_interfaces/msg/whole_body_rolling_command.hpp"
#include "robot_rt_control_interfaces/msg/rolling_joint_control_state.hpp"
#include "robot_rt_control_interfaces/msg/whole_body_rolling_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace ctrl_whole_body_rolling
{
class WholeBodyRollingController final : public controller_interface::ControllerInterface
{
public:
  using Callback = controller_interface::CallbackReturn;
  using InterfaceConfig = controller_interface::InterfaceConfiguration;
  using Transport = ctrl_swerve::ChassisTrajectoryTransport;
  using Whole = robot_motion_interfaces::msg::WholeBodyRollingCommand;
  using Upper = ctrl_rolling_trajectory::RollingTrajectoryAdmission::Batch;
  using State = robot_rt_control_interfaces::msg::WholeBodyRollingState;
  using Query = control_msgs::srv::QueryTrajectoryState;
  using UpperState = robot_rt_control_interfaces::msg::RollingJointControlState;
  using Authority = RollingAuthority::Service;
  using Source = RollingAuthority::Source;
  using Slot = RollingAuthority::Slot;
  // A trusted host supplies both verifiers before activation. They resolve middleware
  // endpoint identities into one authenticated principal. An absent verifier denies writes.
  using CallerVerifier = std::function<Source(const rmw_request_id_t &)>;
  using PublisherVerifier = std::function<Source(const rmw_gid_t &)>;
  bool bind_sources(CallerVerifier caller, PublisherVerifier publisher);
  Callback on_init() override;
  InterfaceConfig command_interface_configuration() const override;
  InterfaceConfig state_interface_configuration() const override;
  Callback on_configure(const rclcpp_lifecycle::State &) override;
  Callback on_activate(const rclcpp_lifecycle::State &) override;
  Callback on_deactivate(const rclcpp_lifecycle::State &) override;
  Callback on_cleanup(const rclcpp_lifecycle::State &) override;
  Callback on_error(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  friend class ControllerTestPeer;
  enum class Scope : std::size_t { upper, base, whole };
  struct Receipt
  {
    std::uint64_t sequence{}, consumed{};
    std::uint8_t result{}, reason{};
    ActivationSession session{};
    std::uint64_t generation{}, epoch{};
  };
  struct Observation
  {
    State state{};
    ctrl_swerve::ChassisTrajectoryStateView chassis{};
    ctrl_swerve::ModuleFeedbackArray feedback{};
    ctrl_swerve::ControlOutput output{};
    std::array<double, 4> steering_rates{};
    bool feedback_valid{};
    ctrl_swerve::coordinated::Phase phase{};
    double remaining{};
    ctrl_rolling_trajectory::JointPoint desired{};
    ctrl_rolling_trajectory::UpperEngineStatus upper{};
    std::uint64_t ticket{}, steady_ns{}, base_command_epoch{};
    bool installed{}, combined{}, ready{}, fault{};
  };
  bool configure_admissions();
  bool load_interface_names();
  bool bind_interfaces();
  ctrl_swerve::ModuleFeedbackArray read_feedback() const noexcept;
  bool observe_upper(std::uint64_t now, bool healthy) noexcept;
  bool observe_base(
    const ctrl_swerve::ModuleFeedbackArray &, std::uint64_t now, bool healthy) noexcept;
  void snapshot(
    const rclcpp::Time &, std::uint64_t now, bool upper_stopped, bool base_stopped) noexcept;
  void update_at(const rclcpp::Time &, std::int64_t period, std::uint64_t now) noexcept;
  void subscribe_commands();
  void refresh();
  void publish_state();
  void query_hold(const Query::Request &, Query::Response &, std::uint64_t now);
  void manage_authority(
    const rmw_request_id_t &, const Authority::Request &, Authority::Response &);
  bool authorized(const rclcpp::MessageInfo &, std::uint8_t scope, std::uint64_t generation) const;
  void accept(
    const Whole &, Scope, std::int64_t ros, std::uint64_t now, std::uint64_t grant_generation = 0);
  void accept_upper(const Upper &, const rclcpp::MessageInfo &);
  void accept_base(const Transport::Command &, const rclcpp::MessageInfo &);
  void accept_whole_body(const Whole &, const rclcpp::MessageInfo &);
  void write_outputs(const ctrl_swerve::ControlOutput &) noexcept;
  static std::uint64_t steady_now_ns() noexcept;

  std::vector<std::string> upper_joints_, commands_, states_;
  std::array<hardware_interface::LoanedCommandInterface *, 23> command_{};
  std::array<hardware_interface::LoanedStateInterface *, 52> state_{};
  WholeBodyRollingExecution execution_{};
  ctrl_swerve::CoreConfig config_{};
  ctrl_swerve::ChassisTrajectoryTiming timing_{};
  std::optional<ctrl_swerve::ControlCore> chassis_;
  std::array<ctrl_swerve::SteeringVelocityObserver, 4> observers_{};
  std::array<double, 4> signs_{};
  std::array<double, 15> thresholds_{}, takeover_{}, window_{};
  std::uint64_t window_start_{}, last_sample_{}, max_period_ns_{}, intervals_{},
    required_intervals_{};
  double feedback_age_ms_{};
  bool upper_stopped_{};
  std::uint64_t state_sequence_{}, generation_{}, initial_epoch_{};
  ActivationSession seed_{}, session_{};
  bool configured_{}, active_{};
  struct StopRequest
  {
    std::uint64_t epoch{};
    bool combined{};
    std::uint64_t grant_generation{};
  };
  infra_triple_buffer::TripleBuffer<StopRequest> stops_{};
  WholeBodyCandidateExchange candidates_{};
  infra_triple_buffer::TripleBuffer<Observation> observations_{};
  Observation rt_{};

  // Only lifecycle transitions and serialized non-RT callbacks touch these fields.
  std::mutex callbacks_;
  RollingAuthority authority_{};
  CallerVerifier caller_verifier_;
  PublisherVerifier publisher_verifier_;
  rclcpp::Service<Authority>::SharedPtr authority_service_;
  ctrl_rolling_trajectory::RollingTrajectoryAdmission upper_admission_{};
  ctrl_swerve::ChassisAdmissionConfig base_config_{};
  std::optional<ctrl_swerve::ChassisTrajectoryAdmission> base_admission_;
  Transport::Configuration configuration_{};
  Transport::Decision base_decision_{};
  Observation observed_{};
  std::array<Receipt, 3> receipts_{};
  std::uint64_t ticket_{}, pending_{}, pending_sequence_{}, stopping_epoch_{}, published_{};
  Scope pending_scope_{};
  bool pending_upper_{}, pending_base_{}, configuration_sent_{};
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Query>::SharedPtr query_service_;
  rclcpp::Subscription<Upper>::SharedPtr upper_subscription_;
  rclcpp::Subscription<Transport::Command>::SharedPtr base_subscription_;
  rclcpp::Subscription<Whole>::SharedPtr whole_subscription_;
  rclcpp::Publisher<State>::SharedPtr state_publisher_;
  rclcpp::Publisher<UpperState>::SharedPtr upper_publisher_;
  ctrl_swerve::CovarianceTable covariances_{};
  sensor_msgs::msg::JointState chassis_joints_{};
  nav_msgs::msg::Odometry odometry_{};
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr chassis_joints_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<Transport::State>::SharedPtr base_publisher_;
  rclcpp::Publisher<Transport::Configuration>::SharedPtr config_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fault_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace ctrl_whole_body_rolling
#endif  // CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_CONTROLLER_HPP_
