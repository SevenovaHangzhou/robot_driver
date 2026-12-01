#include "ctrl_swerve/swerve_controller.hpp"

#include <stdexcept>
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_swerve
{
void SwerveController::declare_trajectory_parameters()
{
  auto_declare<std::string>("command_mode", "velocity");
  auto_declare<bool>("trajectory_clock_synchronized", false);
  auto_declare<double>("trajectory_clock_error_bound_s", 0.0);
  auto_declare<double>("trajectory_handoff_lead_s", 0.0);
  auto_declare<double>("trajectory_clock_jump_tolerance_s", 0.0);
  auto_declare<double>("trajectory_stopped_steering_rate", 0.0);
}
void SwerveController::configure_trajectory_transport(bool configure)
{
  if (configure) {
    const auto mode = get_node()->get_parameter("command_mode").as_string();
    if (mode != "velocity" && mode != "trajectory") {
      throw std::invalid_argument("command_mode must be velocity or trajectory");
    }
    trajectory_mode_ = mode == "trajectory";
  }
  trajectory_transport_.reset();
  if (!trajectory_mode_) { return; }
  const TrajectoryTiming timing{
    get_node()->get_parameter("trajectory_clock_synchronized").as_bool(),
    get_node()->get_parameter("trajectory_clock_error_bound_s").as_double(),
    get_node()->get_parameter("trajectory_handoff_lead_s").as_double(),
    get_node()->get_parameter("trajectory_clock_jump_tolerance_s").as_double(),
    get_node()->get_parameter("trajectory_stopped_steering_rate").as_double(),
    fault_stop_speed_, feedback_timeout_};
  trajectory_transport_ = std::make_unique<TrajectoryTransport>(get_node(), config_, timing);
}
void SwerveController::activate_velocity_subscriptions()
{
  command_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "/rt/base/cmd_vel", robot_interfaces_qos::control(),
    [this, generation = generation_](geometry_msgs::msg::Twist::ConstSharedPtr message) {
      accept_command(*message, generation);
    });
  rotation_subscription_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    "/rt/base/terminal_rotation_request", robot_interfaces_qos::control(),
    [this, generation = generation_](std_msgs::msg::Bool::ConstSharedPtr message) {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (active_.load() && generation == generation_) {
        rotation_buffer_.writeFromNonRT({steady_now(), generation, message->data});
      }
    });
}
}  // namespace ctrl_swerve
