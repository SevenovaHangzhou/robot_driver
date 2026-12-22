#include "ctrl_whole_body_rolling/whole_body_rolling_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <set>

#include "hw_semantic_components/cia402_axis.hpp"
#include "hw_semantic_components/feedback_age.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ctrl_whole_body_rolling
{
using Controller = WholeBodyRollingController;
using Callback = Controller::Callback;
using namespace ctrl_rolling_trajectory;
namespace
{
bool enabled(double value) noexcept
{
  return value >= 0 && value <= 65535 && std::trunc(value) == value &&
         hw_semantic_components::decode_cia402_state(static_cast<std::uint16_t>(value)) ==
           hw_semantic_components::Cia402State::kOperationEnabled;
}
}  // namespace

std::uint64_t Controller::steady_now_ns() noexcept
{
  return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count());
}

Callback Controller::on_init()
{
  for (auto name :
       {"upper_joints", "steering_joints", "drive_joints", "steering_encoders",
        "upper_stop_groups"}) {
    auto_declare<std::vector<std::string>>(name, {});
  }
  for (auto name :
       {"upper_joint_position_lower",
        "upper_joint_position_upper",
        "upper_joint_velocity_limits",
        "upper_joint_acceleration_limits",
        "upper_position_margins",
        "upper_splice_position_tolerances",
        "upper_splice_velocity_tolerances",
        "upper_stop_deceleration",
        "upper_stop_jerk",
        "upper_stopped_velocity",
        "upper_takeover_tolerances",
        "base_module_x",
        "base_module_y",
        "base_steering_min",
        "base_steering_max",
        "base_steering_margin",
        "base_steering_tolerance",
        "wheel_radius",
        "steering_to_yaw_sign",
        "pose_covariance",
        "twist_covariance"}) {
    auto_declare<std::vector<double>>(name, {});
  }
  for (auto name :
       {"upper_buffer_capacity", "upper_max_horizon_ms", "upper_update_timeout_ms",
        "upper_replace_lead_ms", "upper_low_water_guard_ms", "upper_maximum_controller_period_ms",
        "upper_stopped_intervals"}) {
    auto_declare<std::int64_t>(name, 0);
  }
  for (auto name :
       {"base_max_angular_speed",
        "base_max_linear_speed",
        "base_max_wheel_speed",
        "base_max_wheel_acceleration",
        "base_max_steering_slew",
        "base_max_steering_acceleration",
        "base_max_steering_jerk",
        "base_max_steering_braking_acceleration",
        "base_max_steering_braking_jerk",
        "base_max_linear_acceleration",
        "base_max_linear_deceleration",
        "base_max_angular_acceleration",
        "base_max_centripetal_acceleration",
        "base_max_body_jerk",
        "base_max_braking_jerk",
        "base_handoff_margin_s",
        "base_handoff_lead_s",
        "base_max_state_age_s",
        "base_clock_jump_tolerance_s",
        "base_max_wheel_jerk",
        "base_max_encoder_difference",
        "base_encoder_fault_window",
        "base_feedback_timeout",
        "base_stopped_wheel_speed",
        "base_stopped_steering_rate",
        "base_slip_residual_threshold",
        "imu_fallback_covariance_scale",
        "missing_module_covariance_scale",
        "slip_covariance_scale",
        "upper_feedback_age_limit_ms"}) {
    auto_declare<double>(name, 0.0);
  }
  auto_declare<bool>("base_clock_synchronized", false);
  auto_declare<bool>("calibration_verified", false);
  std::random_device random;
  for (auto & b : seed_) {
    b = static_cast<std::uint8_t>(random());
  }
  seed_[8] = (seed_[8] & 0x3fU) | 0x80U;
  return Callback::SUCCESS;
}

bool Controller::load_interface_names()
{
  const auto upper = get_node()->get_parameter("upper_joints").as_string_array();
  const auto steering = get_node()->get_parameter("steering_joints").as_string_array();
  const auto drive = get_node()->get_parameter("drive_joints").as_string_array();
  const auto encoders = get_node()->get_parameter("steering_encoders").as_string_array();
  if (upper.size() != 15 || steering.size() != 4 || drive.size() != 4 || encoders.size() != 4) {
    return false;
  }
  std::set<std::string> used;
  for (auto list : {&upper, &steering, &drive, &encoders}) {
    for (const auto & joint : *list) {
      if (joint.empty() || joint.find('/') != std::string::npos || !used.insert(joint).second) {
        return false;
      }
    }
  }
  upper_joints_ = upper;
  commands_.clear();
  states_.clear();
  for (const auto & joint : upper) {
    commands_.push_back(joint + "/position");
  }
  states_ = commands_;
  for (const auto & joint : steering) {
    commands_.push_back(joint + "/position");
    for (auto suffix : {"/position", "/status_word", "/mode_of_operation_display"}) {
      states_.push_back(joint + suffix);
    }
  }
  for (const auto & joint : drive) {
    commands_.push_back(joint + "/velocity");
    for (auto suffix : {"/position", "/velocity", "/status_word", "/mode_of_operation_display"}) {
      states_.push_back(joint + suffix);
    }
  }
  for (const auto & sensor : encoders) {
    states_.push_back(sensor + "/position");
    states_.push_back(sensor + "/feedback_age_ms");
  }
  states_.push_back("ethercat_domain/process_data_age_ms");
  return commands_.size() == command_.size() && states_.size() == state_.size();
}

bool Controller::configure_admissions()
{
  if (!get_node()->get_parameter("calibration_verified").as_bool()) {
    return false;
  }
  const auto array = [this](const char * name, std::size_t count) {
    const auto values = get_node()->get_parameter(name).as_double_array();
    if (values.size() != count || !std::all_of(values.begin(), values.end(), [](double v) {
          return std::isfinite(v);
        })) {
      throw std::invalid_argument(name);
    }
    return values;
  };
  const auto number = [this](const char * name) {
    const auto x = get_node()->get_parameter(name).as_double();
    if (!std::isfinite(x) || x <= 0.0) {
      throw std::invalid_argument(name);
    }
    return x;
  };
  const auto positive = [this](const char * name) {
    const auto x = get_node()->get_parameter(name).as_int();
    if (x <= 0 || x > std::numeric_limits<std::int64_t>::max() / 1'000'000) {
      throw std::invalid_argument(name);
    }
    return static_cast<std::uint64_t>(x);
  };
  ctrl_swerve::OdometryParameters covariance;
  const auto pose = array("pose_covariance", 6);
  const auto twist = array("twist_covariance", 6);
  std::copy(pose.begin(), pose.end(), covariance.pose_covariance_diagonal.begin());
  std::copy(twist.begin(), twist.end(), covariance.twist_covariance_diagonal.begin());
  covariance.imu_fallback_covariance_scale = number("imu_fallback_covariance_scale");
  covariance.missing_module_covariance_scale = number("missing_module_covariance_scale");
  covariance.slip_covariance_scale = number("slip_covariance_scale");
  covariances_ = ctrl_swerve::covariance_table(covariance);
  WholeBodyExecutionConfiguration runtime{};
  RollingAdmissionConfiguration admission{};
  const auto lower = array("upper_joint_position_lower", 15),
             upper = array("upper_joint_position_upper", 15);
  const auto velocity = array("upper_joint_velocity_limits", 15),
             acceleration = array("upper_joint_acceleration_limits", 15);
  const auto margins = array("upper_position_margins", 15),
             decel = array("upper_stop_deceleration", 15);
  const auto jerk = array("upper_stop_jerk", 15), thresholds = array("upper_stopped_velocity", 15);
  const auto position = array("upper_splice_position_tolerances", 15),
             speed = array("upper_splice_velocity_tolerances", 15);
  const auto takeover = array("upper_takeover_tolerances", 15);
  const auto groups = get_node()->get_parameter("upper_stop_groups").as_string_array();
  if (groups.size() != kAxisCount) {
    return false;
  }
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    if (
      (groups[i] != "arms" && groups[i] != "lift") || decel[i] < acceleration[i] ||
      thresholds[i] < 0 || takeover[i] < 0) {
      return false;
    }
    admission.envelope.axes[i] = {
      lower[i],        upper[i],        velocity[i],     velocity[i], acceleration[i],
      acceleration[i], acceleration[i], acceleration[i], margins[i],  margins[i]};
    admission.buffer.splice_position_tolerance[i] = position[i];
    admission.buffer.splice_velocity_tolerance[i] = speed[i];
    runtime.upper.stop_deceleration[i] = decel[i];
    runtime.upper.stop_jerk[i] = jerk[i];
    runtime.upper.stop_lift[i] = groups[i] == "lift";
    thresholds_[i] = thresholds[i];
    takeover_[i] = takeover[i];
  }
  admission.buffer.capacity = positive("upper_buffer_capacity");
  admission.buffer.max_horizon_ns = positive("upper_max_horizon_ms") * 1'000'000U;
  admission.replace_lead_ns = positive("upper_replace_lead_ms") * 1'000'000U;
  runtime.upper.maximum_period_ns = max_period_ns_ =
    positive("upper_maximum_controller_period_ms") * 1'000'000U;
  runtime.upper.update_timeout_ns = positive("upper_update_timeout_ms") * 1'000'000U;
  runtime.upper.low_water_guard_ns = positive("upper_low_water_guard_ms") * 1'000'000U;
  runtime.upper_envelope = admission.envelope;
  feedback_age_ms_ = number("upper_feedback_age_limit_ms");
  required_intervals_ = positive("upper_stopped_intervals");
  if (!upper_admission_.configure(admission)) {
    return false;
  }
  const auto x = array("base_module_x", 4), y = array("base_module_y", 4),
             radius = array("wheel_radius", 4);
  const auto sign = array("steering_to_yaw_sign", 4), lo = array("base_steering_min", 4),
             hi = array("base_steering_max", 4);
  const auto margin = array("base_steering_margin", 4),
             tolerance = array("base_steering_tolerance", 4);
  auto & c = config_;
  c.trajectory_mode = true;
  for (std::size_t i = 0; i < 4; ++i) {
    if (std::abs(sign[i]) != 1.0) {
      return false;
    }
    signs_[i] = sign[i];
    c.locations[i] = {x[i], y[i]};
    c.wheel_radius[i] = radius[i];
    c.steering_min[i] = lo[i];
    c.steering_max[i] = hi[i];
    c.steering_limit_margin[i] = margin[i];
    c.steering_limit_tolerance[i] = tolerance[i];
  }
  c.max_encoder_difference = number("base_max_encoder_difference");
  c.encoder_fault_window = number("base_encoder_fault_window");
  c.slip_residual_threshold = number("base_slip_residual_threshold");
  c.max_update_period = number("base_max_state_age_s");
  c.max_linear_speed = number("base_max_linear_speed");
  c.max_angular_speed = number("base_max_angular_speed");
  c.max_linear_acceleration = number("base_max_linear_acceleration");
  c.max_linear_deceleration = number("base_max_linear_deceleration");
  c.max_angular_acceleration = number("base_max_angular_acceleration");
  c.max_centripetal_acceleration = number("base_max_centripetal_acceleration");
  c.max_body_jerk = number("base_max_body_jerk");
  c.max_braking_jerk = number("base_max_braking_jerk");
  c.max_wheel_speed = number("base_max_wheel_speed");
  c.max_wheel_acceleration = number("base_max_wheel_acceleration");
  c.max_wheel_jerk = number("base_max_wheel_jerk");
  c.setpoint.maximum_steering_slew_radps = number("base_max_steering_slew");
  c.setpoint.maximum_steering_acceleration_radps2 = number("base_max_steering_acceleration");
  c.setpoint.maximum_steering_jerk_radps3 = number("base_max_steering_jerk");
  c.max_steering_braking_acceleration = number("base_max_steering_braking_acceleration");
  c.max_steering_braking_jerk = number("base_max_steering_braking_jerk");
  timing_ = {
    get_node()->get_parameter("base_clock_synchronized").as_bool(),
    number("base_handoff_lead_s"),
    number("base_handoff_margin_s"),
    number("base_clock_jump_tolerance_s"),
    number("base_stopped_wheel_speed"),
    number("base_stopped_steering_rate"),
    number("base_feedback_timeout")};
  chassis_.emplace(c);
  base_config_ = Transport::configure_admission(c, timing_, configuration_);
  runtime.base_limits = base_config_.limits;
  runtime.base_handoff_margin_s = timing_.margin_s;
  return execution_.configure(runtime);
}

Controller::InterfaceConfig Controller::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL, commands_};
}
Controller::InterfaceConfig Controller::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL, states_};
}

bool Controller::bind_interfaces()
{
  const auto bind = [](auto & handles, const auto & names, auto & slots) {
    if (handles.size() != slots.size()) {
      return false;
    }
    slots.fill(nullptr);
    for (auto & handle : handles) {
      const auto it = std::find(names.begin(), names.end(), handle.get_name());
      if (it == names.end()) {
        return false;
      }
      auto & slot = slots[static_cast<std::size_t>(it - names.begin())];
      if (slot) {
        return false;
      }
      slot = &handle;
    }
    return true;
  };
  return bind(command_interfaces_, commands_, command_) && bind(state_interfaces_, states_, state_);
}

ctrl_swerve::ModuleFeedbackArray Controller::read_feedback() const noexcept
{
  ctrl_swerve::ModuleFeedbackArray feedback{};
  const auto fresh = [this](std::size_t i) {
    return hw_semantic_components::feedback_fresh(
      state_[i]->get_value(), timing_.feedback_max_age_s * 1000.0);
  };
  for (std::size_t i = 0; i < 4; ++i) {
    const auto s = 15 + 3 * i, d = 27 + 4 * i, e = 43 + 2 * i;
    feedback[i] = {
      state_[s]->get_value() * signs_[i],
      state_[e]->get_value(),
      state_[d]->get_value(),
      state_[d + 1]->get_value(),
      fresh(51),
      enabled(state_[s + 1]->get_value()) && state_[s + 2]->get_value() == 8 &&
        enabled(state_[d + 2]->get_value()) && state_[d + 3]->get_value() == 9,
      fresh(e + 1)};
  }
  return feedback;
}

Callback Controller::on_configure(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> guard(callbacks_);
  if (active_ || configured_) {
    return Callback::ERROR;
  }
  try {
    if (!load_interface_names() || !configure_admissions()) {
      return Callback::ERROR;
    }
    subscribe_commands();
    configured_ = true;
    return Callback::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Rolling configuration rejected: %s", error.what());
    return Callback::ERROR;
  }
}

Callback Controller::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> guard(callbacks_);
  if (
    !configured_ || active_ || !bind_interfaces() || generation_ >= UINT32_MAX ||
    initial_epoch_ == UINT64_MAX ||
    !hw_semantic_components::feedback_fresh(state_[51]->get_value(), feedback_age_ms_)) {
    return Callback::ERROR;
  }
  JointPoint anchor{};
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    const double measured = state_[i]->get_value(), previous = command_[i]->get_value();
    if (
      !std::isfinite(measured) ||
      (!std::isnan(previous) &&
       (!std::isfinite(previous) || std::abs(measured - previous) > takeover_[i]))) {
      return Callback::ERROR;
    }
    anchor.positions[i] = std::isnan(previous) ? measured : previous;
  }
  const auto feedback = read_feedback();
  if (!upper_admission_.reset(anchor) || !chassis_->activate(feedback)) {
    return Callback::ERROR;
  }
  ++generation_;
  ++initial_epoch_;
  session_ = seed_;
  for (unsigned i = 0; i < 8; ++i) {
    session_[i] ^= static_cast<std::uint8_t>(generation_ >> (8 * i));
  }
  const auto now = steady_now_ns();
  if (!execution_.reset(
        session_, generation_, initial_epoch_, anchor, initial_epoch_, chassis_->hold_positions(),
        now)) {
    chassis_->deactivate();
    return Callback::ERROR;
  }
  base_config_.session = configuration_.activation_session.uuid = session_;
  configuration_.configuration_id = generation_;
  base_admission_.emplace(execution_.base().executor(), base_config_);
  for (auto & observer : observers_) {
    observer.reset();
  }
  (void)candidates_.acquire();
  (void)observations_.acquire();
  observed_ = Observation{};
  rt_ = Observation{};
  receipts_ = {};
  base_decision_ = {};
  state_sequence_ = ticket_ = pending_ = published_ = stopping_epoch_ = window_start_ =
    last_sample_ = intervals_ = 0;
  configuration_sent_ = upper_stopped_ = false;
  (void)stops_.acquire();
  ctrl_swerve::ControlOutput hold{};
  hold.steering_position = chassis_->hold_positions();
  write_outputs(hold);
  authority_.activate(session_);
  active_ = true;
  return Callback::SUCCESS;
}

Callback Controller::on_deactivate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> guard(callbacks_);
  if (active_) {
    active_ = false;
    authority_.deactivate();
    initial_epoch_ = execution_.status().epoch;
    for (std::size_t i = 19; i < 23; ++i) {
      command_[i]->set_value(0.0);
    }
    chassis_->deactivate();
    base_admission_.reset();
    command_.fill(nullptr);
    state_.fill(nullptr);
  }
  return Callback::SUCCESS;
}

Callback Controller::on_cleanup(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> guard(callbacks_);
  if (active_) {
    return Callback::ERROR;
  }
  timer_.reset();
  authority_service_.reset();
  caller_verifier_ = {};
  publisher_verifier_ = {};
  query_service_.reset();
  upper_subscription_.reset();
  base_subscription_.reset();
  whole_subscription_.reset();
  state_publisher_.reset();
  upper_publisher_.reset();
  base_publisher_.reset();
  chassis_joints_publisher_.reset();
  odometry_publisher_.reset();
  config_publisher_.reset();
  fault_publisher_.reset();
  group_.reset();
  chassis_.reset();
  configured_ = false;
  return Callback::SUCCESS;
}

Callback Controller::on_error(const rclcpp_lifecycle::State & state)
{
  on_deactivate(state);
  return on_cleanup(state);
}

bool Controller::observe_upper(std::uint64_t now, bool healthy) noexcept
{
  if (!healthy || !last_sample_ || now <= last_sample_ || now - last_sample_ > max_period_ns_) {
    window_start_ = 0;
    upper_stopped_ = false;
  }
  last_sample_ = now;
  if (!healthy) {
    return false;
  }
  if (!window_start_ || ++intervals_ >= required_intervals_) {
    const double dt = static_cast<double>(now - window_start_) * 1e-9;
    upper_stopped_ = window_start_ != 0;
    for (std::size_t i = 0; i < kAxisCount; ++i) {
      const auto q = state_[i]->get_value();
      upper_stopped_ = upper_stopped_ && std::abs(q - window_[i]) <= thresholds_[i] * dt;
      window_[i] = q;
    }
    intervals_ = 0;
    window_start_ = now;
  }
  return upper_stopped_;
}

bool Controller::observe_base(
  const ctrl_swerve::ModuleFeedbackArray & feedback, std::uint64_t now, bool healthy) noexcept
{
  auto & rates = rt_.steering_rates;
  for (std::size_t i = 0; i < 4; ++i) {
    const auto & limit = base_config_.geometry.steering[i];
    rates[i] = observers_[i].observe(
      feedback[i].steering_angle, state_[44 + 2 * i]->get_value(), static_cast<double>(now) * 1e-9,
      healthy && feedback[i].encoder_valid, timing_.feedback_max_age_s,
      limit.minimum_rad + limit.margin_rad, limit.maximum_rad - limit.margin_rad,
      config_.setpoint.maximum_steering_slew_radps, limit.measurement_tolerance_rad);
  }
  return healthy && Transport::stopped(feedback, rates, config_, timing_);
}

void Controller::write_outputs(const ctrl_swerve::ControlOutput & output) noexcept
{
  const auto & desired = execution_.upper().desired();
  if (execution_.upper().status().reference_valid) {
    for (std::size_t i = 0; i < kAxisCount; ++i) {
      command_[i]->set_value(desired.positions[i]);
    }
  }
  for (std::size_t i = 0; i < 4; ++i) {
    if (std::isfinite(output.steering_position[i])) {
      command_[15 + i]->set_value(output.steering_position[i] * signs_[i]);
    }
    command_[19 + i]->set_value(output.drive_velocity[i]);
  }
}

void Controller::update_at(
  const rclcpp::Time & stamp, std::int64_t period, std::uint64_t now) noexcept
{
  const auto feedback = read_feedback();
  const bool valid = period > 0 && static_cast<std::uint64_t>(period) <= max_period_ns_;
  bool upper_ok = hw_semantic_components::feedback_fresh(state_[51]->get_value(), feedback_age_ms_);
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    upper_ok = upper_ok && std::isfinite(state_[i]->get_value());
  }
  const bool base_ok = chassis_->feedback_ready(feedback) && !chassis_->hold_fault_latched();
  const auto * frame = candidates_.acquire();
  const auto * request = stops_.acquire();
  const bool stop = request && request->epoch == execution_.status().epoch;
  if (stop) {
    execution_.cancel(now, request->combined, request->grant_generation);
  }
  if (frame) {
    rt_.ticket = frame->ticket;
    rt_.installed =
      !stop && valid && upper_ok && base_ok &&
      execution_.install(
        frame->candidate, frame->candidate.upper_present ? &frame->upper_image : nullptr,
        frame->candidate.base_present ? &frame->base_image : nullptr,
        now) == InstallResult::accepted;
    if (rt_.installed && frame->candidate.base_present) {
      rt_.base_command_epoch = frame->candidate.identity.epoch;
    }
  }
  execution_.step({now, valid ? static_cast<std::uint64_t>(period) : 0U, valid}, upper_ok, base_ok);
  auto & base = execution_.base();
  const auto output = chassis_->update_reference(
    feedback, base.state().reference, static_cast<double>(period) * 1e-9,
    base.state().reference_valid);
  if (output.status != ctrl_swerve::ControlStatus::running && !base.status().fault) {
    base.step({now, false});
    execution_.stop(now, StopSide::base, WholeBodyOutcome::fault);
  }
  write_outputs(output);
  const bool upper_still =
    observe_upper(now, upper_ok && valid && !execution_.status().upper.fault);
  rt_.feedback = feedback;
  rt_.output = output;
  rt_.feedback_valid = base_ok && valid && !base.status().fault &&
                       output.status == ctrl_swerve::ControlStatus::running;
  const bool base_still = observe_base(feedback, now, rt_.feedback_valid);
  snapshot(stamp, now, upper_still, base_still);
}

controller_interface::return_type Controller::update(
  const rclcpp::Time & stamp, const rclcpp::Duration & period)
{
  if (!active_) {
    return controller_interface::return_type::ERROR;
  }
  update_at(stamp, period.nanoseconds(), steady_now_ns());
  return controller_interface::return_type::OK;
}
}  // namespace ctrl_whole_body_rolling
PLUGINLIB_EXPORT_CLASS(
  ctrl_whole_body_rolling::WholeBodyRollingController, controller_interface::ControllerInterface)
