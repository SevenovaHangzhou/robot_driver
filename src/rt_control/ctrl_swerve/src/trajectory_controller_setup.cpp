#include "ctrl_swerve/swerve_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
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
  // command_mode=governed: cmd_vel through the deterministic twist governor (no default lead).
  auto_declare<double>("governor_handoff_lead_s", 0.0);
  auto_declare<double>("governor_command_timeout_s", 0.5);
  auto_declare<double>("governor_maximum_stop_s", coordinated::GovernorOptions{}.maximum_stop_s);
  // Drive-motor jerk capability; governed mode proves the body limits cannot exceed it.
  auto_declare<double>("max_wheel_jerk", 0.0);
}
void SwerveController::configure_trajectory_transport(bool configure)
{
  if (configure) {
    const auto mode = get_node()->get_parameter("command_mode").as_string();
    if (mode != "velocity" && mode != "trajectory" && mode != "governed") {
      throw std::invalid_argument("command_mode must be velocity, trajectory or governed");
    }
    trajectory_mode_ = mode == "trajectory";
    governed_mode_ = mode == "governed";
  }
  trajectory_transport_.reset();
  twist_executor_.reset();
  if (governed_mode_) {
    const auto geometry = coordinated_geometry(config_);
    const auto limits = coordinated_limits(config_);
    // No per-wheel jerk bound exists in the coordinated envelope. A wheel speed is the
    // projection of its velocity vector w on the heading, so |s''| <= |w''| + |w'| |theta'|
    // with |w''| <= sqrt(2) * equivalent jerk and |w'| <= planar + R * angular acceleration.
    double radius = 0.0;
    for (const auto & location : config_.locations) {
      radius = std::max(radius, std::hypot(location.x, location.y));
    }
    const double wheel_acceleration_bound =
      std::max(limits.linear_acceleration, limits.linear_deceleration) +
      radius * limits.angular_acceleration;
    const double wheel_jerk_bound =
      std::sqrt(2.0) * std::max(limits.equivalent_jerk, limits.braking_jerk) +
      wheel_acceleration_bound * config_.setpoint.maximum_steering_slew_radps;
    const double wheel_jerk = get_node()->get_parameter("max_wheel_jerk").as_double();
    if (!coordinated::valid_limits(limits) || !std::isfinite(wheel_jerk_bound) ||
      !(wheel_jerk_bound <= wheel_jerk))
    {
      throw std::invalid_argument(
        "governed mode needs finite coordinated limits and max_wheel_jerk >= " +
        std::to_string(wheel_jerk_bound) + " m/s^3 implied by the body limits");
    }
    coordinated::GovernorOptions options;
    options.maximum_stop_s = get_node()->get_parameter("governor_maximum_stop_s").as_double();
    const coordinated::TwistTiming timing{
      get_node()->get_parameter("governor_handoff_lead_s").as_double(),
      get_node()->get_parameter("governor_command_timeout_s").as_double(),
      coordinated::TwistTiming{}.retry_interval_s};
    twist_executor_ = std::make_unique<coordinated::TwistExecutor>(
      geometry, limits, options, timing);
    return;
  }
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
