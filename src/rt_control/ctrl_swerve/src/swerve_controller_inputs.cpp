// Non-RT inputs of the swerve controller: ROS subscriptions and steering-motion staging.
// Kept out of on_activate, which runs in the 1 kHz RT thread (ELECTRI-276).
#include "ctrl_swerve/swerve_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <vector>
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_swerve
{
std::string SwerveController::stage_steering_motion(const std::vector<rclcpp::Parameter> & changes)
{
  // Non-RT (parameter service). Ranges against the hard caps are already checked by the caller.
  const std::set<std::string> steering = {"max_steering_slew",     "max_steering_acceleration",
                                          "max_steering_jerk",     "alignment_threshold",
                                          "align_first_threshold", "align_first_release"};
  if (std::none_of(changes.begin(), changes.end(), [&](const rclcpp::Parameter & change) {
        return steering.count(change.get_name()) != 0U;
      })) {
    return {};
  }
  auto value = [&](const char * name) {
    for (const auto & change : changes) {
      if (change.get_name() == name) {
        return change.as_double();
      }
    }
    return get_node()->get_parameter(name).as_double();
  };
  std::unique_lock<std::mutex> lock(staging_mutex_);
  if (!staging_configured_) {
    return {};  // on_configure reads the values it needs
  }
  auto config = staged_config_;
  const bool align_first = align_first_;
  lock.unlock();
  config.setpoint.maximum_steering_slew_radps = value("max_steering_slew");
  config.setpoint.maximum_steering_acceleration_radps2 = value("max_steering_acceleration");
  config.setpoint.maximum_steering_jerk_radps3 = value("max_steering_jerk");
  // Each drive mode has its own operator-tunable gate; the mode itself is fixed at configure.
  config.setpoint.alignment_threshold_rad =
    value(align_first ? "align_first_threshold" : "alignment_threshold");
  if (align_first) {
    config.setpoint.alignment_release_rad = value("align_first_release");
    if (!(config.setpoint.alignment_release_rad <= config.setpoint.alignment_threshold_rad)) {
      return "align_first_release must be in (0, align_first_threshold]";
    }
  }
  std::unique_ptr<ControlCore> candidate;
  try {
    candidate = std::make_unique<ControlCore>(config);
  } catch (const std::exception & error) {
    return std::string("steering motion parameters rejected: ") + error.what();
  }
  lock.lock();
  staged_config_ = config;
  staged_core_ = std::move(candidate);
  retired_core_.reset();
  lock.unlock();
  RCLCPP_INFO(
    get_node()->get_logger(),
    "steering motion staged for the next activation: slew %.1f deg/s, acceleration %.1f "
    "deg/s^2, jerk %.1f deg/s^3, alignment gate %.1f deg, release %.1f deg",
    config.setpoint.maximum_steering_slew_radps * 180.0 / M_PI,
    config.setpoint.maximum_steering_acceleration_radps2 * 180.0 / M_PI,
    config.setpoint.maximum_steering_jerk_radps3 * 180.0 / M_PI,
    config.setpoint.alignment_threshold_rad * 180.0 / M_PI,
    (align_first ? config.setpoint.alignment_release_rad
                 : config.setpoint.alignment_threshold_rad) *
      180.0 / M_PI);
  return {};
}

void SwerveController::create_subscriptions()
{
  // Non-RT (configure). Each callback keeps only samples received after the current activation.
  auto received = [](const rclcpp::MessageInfo & info) {
    return static_cast<int64_t>(info.get_rmw_message_info().received_timestamp);
  };
  command_subscription_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "/rt/base/cmd_vel", robot_interfaces_qos::control(),
    [this, received](
      geometry_msgs::msg::Twist::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
      accept_command(*message, received(info));
    });
  rotation_subscription_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    "/rt/base/terminal_rotation_request", robot_interfaces_qos::control(),
    [this, received](
      std_msgs::msg::Bool::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
      accept_rotation(message->data, received(info));
    });
  if (imu_enabled_) {
    imu_subscription_ = get_node()->create_subscription<sensor_msgs::msg::Imu>(
      "~/imu", robot_interfaces_qos::fast_state(),
      [this, received](
        sensor_msgs::msg::Imu::ConstSharedPtr message, const rclcpp::MessageInfo & info) {
        accept_imu(*message, received(info));
      });
  }
}

void SwerveController::accept_command(
  const geometry_msgs::msg::Twist & message, int64_t received_system_ns)
{
  std::lock_guard<std::mutex> guard(lifecycle_mutex_);
  if (!active_.load() || !ready_.load() || received_system_ns <= accept_after_system_ns_) {
    return;
  }
  Command command{
    {message.linear.x, message.linear.y, message.angular.z},
    steady_now(),
    generation_,
    std::isfinite(message.linear.x) && std::isfinite(message.linear.y) &&
      std::isfinite(message.angular.z) && message.linear.z == 0.0 && message.angular.x == 0.0 &&
      message.angular.y == 0.0};
  command_buffer_.writeFromNonRT(command);
}

void SwerveController::accept_rotation(bool requested, int64_t received_system_ns)
{
  std::lock_guard<std::mutex> guard(lifecycle_mutex_);
  if (active_.load() && received_system_ns > accept_after_system_ns_) {
    rotation_buffer_.writeFromNonRT({steady_now(), generation_, requested});
  }
}
}  // namespace ctrl_swerve
