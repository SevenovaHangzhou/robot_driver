#include "ctrl_swerve/swerve_controller.hpp"

#include <cmath>
#include <stdexcept>

namespace ctrl_swerve
{
void SwerveController::declare_trajectory_parameters()
{
  auto_declare<std::string>("command_mode","velocity");
  auto_declare<bool>("trajectory_clock_synchronized",false);
  for (const char * name : {"trajectory_handoff_lead_s","trajectory_clock_jump_tolerance_s",
    "trajectory_handoff_margin_s","trajectory_stopped_steering_rate","trajectory_stopped_wheel_speed",
    "max_wheel_jerk","max_linear_deceleration","max_braking_jerk","max_centripetal_acceleration",
    "max_steering_braking_acceleration","max_steering_braking_jerk"})
  {auto_declare<double>(name,0.0);}
}
void SwerveController::configure_trajectory()
{
  const auto number=[this](const char * name){return get_node()->get_parameter(name).as_double();};
  config_.max_wheel_jerk=number("max_wheel_jerk");
  config_.max_linear_deceleration=number("max_linear_deceleration");
  config_.max_braking_jerk=number("max_braking_jerk");
  config_.max_centripetal_acceleration=number("max_centripetal_acceleration");
  config_.max_steering_braking_acceleration=number("max_steering_braking_acceleration");
  config_.max_steering_braking_jerk=number("max_steering_braking_jerk");
  ChassisTrajectoryTiming timing{};
  timing.synchronized=get_node()->get_parameter("trajectory_clock_synchronized").as_bool();
  timing.lead_s=number("trajectory_handoff_lead_s");
  timing.margin_s=number("trajectory_handoff_margin_s");
  timing.jump_tolerance_s=number("trajectory_clock_jump_tolerance_s");
  timing.stopped_steering_rate=number("trajectory_stopped_steering_rate");
  timing.stopped_wheel_speed=number("trajectory_stopped_wheel_speed");
  timing.feedback_max_age_s=feedback_timeout_;
  trajectory_transport_=std::make_unique<ChassisTrajectoryTransport>(get_node(),config_,timing);
}
void SwerveController::activate_trajectory(const ModuleFeedbackArray & feedback)
{
  std::array<double,4> angles{};
  for(std::size_t i=0;i<4;++i) {angles[i]=feedback[i].steering_position;}
  trajectory_transport_->activate(angles,get_node()->now().nanoseconds(),steady_now());
  trajectory_publish_elapsed_=0.0;
}
controller_interface::return_type SwerveController::update_trajectory(
  const rclcpp::Time & time,const rclcpp::Duration & period)
{
  const auto now=steady_now();
  const auto feedback=read_feedback();
  const double dt=period.seconds();
  bool healthy=core_->feedback_ready(feedback) && !core_->hold_fault_latched() &&
    !fault_latched_.load() && std::isfinite(dt) && dt>0. && dt<=config_.max_update_period;
  observe_steering(feedback,time,now,healthy);
  const auto & view=trajectory_transport_->step(time,now,healthy,feedback,observed_steering_rates_);
  const auto imu=*imu_buffer_.readFromRT();
  const auto yaw=imu_enabled_ && imu.valid && imu.generation==generation_ &&
    now>=imu.received_ns && static_cast<double>(now-imu.received_ns)*1e-9<=imu_timeout_ ?
    std::optional<YawSample>(imu.yaw):std::nullopt;
  last_output_=core_->update_reference(feedback,view.reference,dt,view.reference_valid,yaw);
  if(!write_output(last_output_)) {
    last_output_.status=ControlStatus::steering_limit;
    healthy=false;
  }
  if(view.progress.state==ChassisTrajectoryState::fault) {
    last_output_.status=ControlStatus::feedback_fault;
    healthy=false;
  }
  if(last_output_.status==ControlStatus::feedback_fault ||
    last_output_.status==ControlStatus::steering_hold_fault ||
    last_output_.status==ControlStatus::steering_limit) {
    trajectory_transport_->step(time,now,false,feedback,observed_steering_rates_);
    healthy=false;
  }
  status_.store(last_output_.status);
  track_fault(last_output_.status,feedback,now);
  ready_.store(healthy && !fault_latched_.load());
  trajectory_publish_elapsed_+=std::isfinite(dt) && dt>0.?dt:0.;
  if(trajectory_publish_elapsed_>=0.02) {
    trajectory_transport_->publish(time,view,feedback,observed_steering_rates_);
    if(realtime_odometry_->trylock()) {
      auto & message=realtime_odometry_->msg_;
      message.header.stamp=time;
      message.pose.pose.position.x=last_output_.pose.x_m;
      message.pose.pose.position.y=last_output_.pose.y_m;
      message.pose.pose.orientation.z=std::sin(last_output_.pose.heading_rad/2.0);
      message.pose.pose.orientation.w=std::cos(last_output_.pose.heading_rad/2.0);
      message.twist.twist.linear.x=last_output_.measured_twist.vx_mps;
      message.twist.twist.linear.y=last_output_.measured_twist.vy_mps;
      message.twist.twist.angular.z=last_output_.measured_twist.omega_radps;
      const std::size_t covariance=(last_output_.imu_fallback?1U:0U)+
        (last_output_.valid_modules<4?2U:0U)+(last_output_.slip_detected?4U:0U);
      message.pose.covariance=covariances_[covariance].pose;
      message.twist.covariance=covariances_[covariance].twist;
      realtime_odometry_->unlockAndPublish();
    }
    trajectory_publish_elapsed_=std::fmod(trajectory_publish_elapsed_,0.02);
  }
  return controller_interface::return_type::OK;
}
}  // namespace ctrl_swerve
