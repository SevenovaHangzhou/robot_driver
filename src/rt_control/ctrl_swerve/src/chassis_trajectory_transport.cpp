#include "ctrl_swerve/chassis_trajectory_transport.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_swerve
{
static_assert(ChassisTrajectoryTransport::Command::MAX_HANDOFF_NS == kMaximumHandoffNs);
static_assert(
  ChassisTrajectoryTransport::Command::MAX_SEGMENTS == coordinated::kMaximumTrajectorySegments);
namespace
{
std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}
std::int64_t nanoseconds(double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0 || seconds >= 9e9) {
    throw std::invalid_argument("invalid trajectory timing");
  }
  return static_cast<std::int64_t>(seconds * 1e9);
}
std::uint8_t reason(AdmissionReason value)
{
  using S = ChassisTrajectoryTransport::State;
  switch (value) {
    case AdmissionReason::accepted:
    case AdmissionReason::stop_accepted:
      return S::REASON_NONE;
    case AdmissionReason::session:
      return S::REASON_SESSION;
    case AdmissionReason::epoch:
      return S::REASON_EPOCH;
    case AdmissionReason::sequence:
      return S::REASON_SEQUENCE;
    case AdmissionReason::not_ready:
      return S::REASON_NOT_READY;
    case AdmissionReason::clock_unconfirmed:
      return S::REASON_CLOCK_UNCONFIRMED;
    case AdmissionReason::clock_jump:
      return S::REASON_CLOCK_JUMP;
    case AdmissionReason::late_lead:
      return S::REASON_LATE_LEAD;
    case AdmissionReason::limits_version:
      return S::REASON_LIMITS_VERSION;
    case AdmissionReason::geometry:
      return S::REASON_GEOMETRY;
    case AdmissionReason::busy:
      return S::REASON_BUSY;
    case AdmissionReason::not_stopped:
      return S::REASON_NOT_STOPPED;
    case AdmissionReason::limit:
      return S::REASON_LIMIT;
    case AdmissionReason::stop_reserve:
      return S::REASON_STOP_RESERVE;
    case AdmissionReason::continuity:
      return S::REASON_CONTINUITY;
    case AdmissionReason::late_handoff:
      return S::REASON_LATE_HANDOFF;
    case AdmissionReason::base_changed:
      return S::REASON_BASE_CHANGED;
    case AdmissionReason::capacity:
      return S::REASON_CAPACITY;
    case AdmissionReason::horizon:
      return S::REASON_HORIZON;
  }
  return S::REASON_NOT_READY;
}
}  // namespace
CovarianceTable covariance_table(const OdometryParameters & parameters)
{
  CovarianceTable result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] =
      make_odometry_covariances(parameters, (i & 1U) != 0, (i & 2U) != 0 ? 0U : 4U, (i & 4U) != 0);
    for (const auto * matrix : {&result[i].pose, &result[i].twist}) {
      if (!std::all_of(matrix->begin(), matrix->end(), [](double v) { return std::isfinite(v); })) {
        throw std::invalid_argument("Swerve covariance overflow");
      }
    }
  }
  return result;
}

void initialize_chassis_joints(sensor_msgs::msg::JointState & joints)
{
  joints.header.frame_id = "base_footprint";
  joints.name.clear();
  joints.name.reserve(8);
  for (unsigned i = 1; i <= 4; ++i) {
    joints.name.push_back("module_" + std::to_string(i) + "_steering");
    joints.name.push_back("module_" + std::to_string(i) + "_wheel");
  }
  joints.position.resize(8);
  joints.velocity.resize(8);
}

void fill_chassis_joints(
  sensor_msgs::msg::JointState & joints, const ModuleFeedbackArray & feedback,
  const std::array<double, 4> & rates) noexcept
{
  for (std::size_t i = 0; i < feedback.size(); ++i) {
    joints.position[2 * i] = feedback[i].steering_position;
    joints.position[2 * i + 1] = feedback[i].wheel_position;
    joints.velocity[2 * i] = rates[i];
    joints.velocity[2 * i + 1] = feedback[i].wheel_velocity;
  }
}

void fill_chassis_odometry(
  nav_msgs::msg::Odometry & message, const ControlOutput & output,
  const CovarianceTable & covariances) noexcept
{
  message.pose.pose.position.x = output.pose.x_m;
  message.pose.pose.position.y = output.pose.y_m;
  message.pose.pose.orientation.z = std::sin(output.pose.heading_rad / 2.0);
  message.pose.pose.orientation.w = std::cos(output.pose.heading_rad / 2.0);
  message.twist.twist.linear.x = output.measured_twist.vx_mps;
  message.twist.twist.linear.y = output.measured_twist.vy_mps;
  message.twist.twist.angular.z = output.measured_twist.omega_radps;
  const auto index = (output.imu_fallback ? 1U : 0U) + (output.valid_modules < 4 ? 2U : 0U) +
                     (output.slip_detected ? 4U : 0U);
  message.pose.covariance = covariances[index].pose;
  message.twist.covariance = covariances[index].twist;
}

ChassisAdmissionConfig ChassisTrajectoryTransport::configure_admission(
  const CoreConfig & config, const ChassisTrajectoryTiming & timing, Configuration & configuration)
{
  ChassisAdmissionConfig admission{};
  if (
    !coordinated::valid_limits(coordinated_limits(config)) ||
    !wheel_jerk_capability_sufficient(config) || timing.lead_s <= 0. ||
    timing.jump_tolerance_s <= 0. || !std::isfinite(timing.jump_tolerance_s) ||
    timing.stopped_wheel_speed <= 0. || !std::isfinite(timing.stopped_wheel_speed) ||
    timing.stopped_steering_rate <= 0. || !std::isfinite(timing.stopped_steering_rate)) {
    throw std::invalid_argument(
      "trajectory requires explicit valid limits, timing and stop thresholds");
  }
  admission.geometry = coordinated_geometry(config);
  admission.limits = coordinated_limits(config);
  admission.handoff_lead_ns = nanoseconds(timing.lead_s);
  admission.max_state_age_ns = nanoseconds(config.max_update_period);
  admission.clock_jump_tolerance_ns = nanoseconds(timing.jump_tolerance_s);
  admission.handoff_margin_s = timing.margin_s;
  (void)nanoseconds(timing.margin_s);
  auto & c = configuration.configuration;
  const auto & limits = admission.limits;
  for (std::size_t i = 0; i < 4; ++i) {
    c.module_x[i] = config.locations[i].x;
    c.module_y[i] = config.locations[i].y;
    c.wheel_radius[i] = config.wheel_radius[i];
    c.steering_min[i] = config.steering_min[i] + config.steering_limit_margin[i];
    c.steering_max[i] = config.steering_max[i] - config.steering_limit_margin[i];
    const auto & m = limits.modules[i];
    c.max_steering_rate[i] = m.steering_speed;
    c.max_steering_acceleration[i] = m.steering_acceleration;
    c.max_steering_jerk[i] = m.steering_jerk;
    c.max_wheel_speed[i] = m.wheel_speed;
    c.max_wheel_acceleration[i] = m.wheel_acceleration;
    c.max_steering_braking_acceleration[i] = m.steering_braking_acceleration;
    c.max_steering_braking_jerk[i] = m.steering_braking_jerk;
  }
  c.max_linear_speed = limits.linear_speed;
  c.max_angular_speed = limits.angular_speed;
  c.max_linear_acceleration = limits.linear_acceleration;
  c.max_angular_acceleration = limits.angular_acceleration;
  c.max_equivalent_jerk = limits.equivalent_jerk;
  c.max_linear_deceleration = limits.linear_deceleration;
  c.max_braking_jerk = limits.braking_jerk;
  c.max_centripetal_acceleration = limits.centripetal_acceleration;
  c.minimum_lead_s = timing.lead_s;
  c.max_update_period_s = config.max_update_period;
  c.clock_jump_tolerance_s = timing.jump_tolerance_s;
  c.feedback_max_age_s = timing.feedback_max_age_s;
  c.stopped_wheel_speed = timing.stopped_wheel_speed;
  c.stopped_steering_rate = timing.stopped_steering_rate;
  configuration.limits_version = chassis_limits_version(admission.geometry, limits);
  return admission;
}

ChassisTrajectoryTransport::ChassisTrajectoryTransport(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const CoreConfig & config,
  const ChassisTrajectoryTiming & timing)
: node_(node),
  core_config_(config),
  timing_(timing),
  executor_(coordinated_limits(config), timing.margin_s)
{
  admission_config_ = configure_admission(config, timing, configuration_);
  std::random_device random;
  for (auto & byte : session_seed_) {
    byte = static_cast<std::uint8_t>(random());
  }
  session_seed_[6] = (session_seed_[6] & 0x0fU) | 0x40U;
  session_seed_[8] = (session_seed_[8] & 0x3fU) | 0x80U;
  publisher_ =
    node_->create_publisher<State>("/rt/rolling/base/state", robot_interfaces_qos::rolling_state());
  realtime_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(publisher_);
  configuration_publisher_ = node_->create_publisher<Configuration>(
    "/rt/rolling/base/configuration", robot_interfaces_qos::latched());
  joints_publisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(
    "/rt_control/chassis/joint_states", rclcpp::SensorDataQoS());
  joints_ = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
    joints_publisher_);
  initialize_chassis_joints(joints_->msg_);
  subscription_ = node_->create_subscription<Command>(
    "/rt/rolling/base/command", robot_interfaces_qos::control(),
    [this](Command::ConstSharedPtr message) { accept(*message); });
}
void ChassisTrajectoryTransport::activate(const std::array<double, 4> & angles)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (activation_ == std::numeric_limits<std::uint64_t>::max()) {
    throw std::overflow_error("activation exhausted");
  }
  ++activation_;
  admission_config_.session = session_seed_;
  for (unsigned i = 0; i < 8; ++i) {
    admission_config_.session[i] ^= static_cast<std::uint8_t>(activation_ >> (8 * i));
  }
  configuration_.activation_session.uuid = admission_config_.session;
  configuration_.configuration_id = activation_;
  executor_.reset(1U, angles);
  (void)observations_.acquire();
  observed_ = {executor_.state(), false};
  measured_stopped_ = false;
  admission_.emplace(executor_, admission_config_);
  (void)decisions_.acquire();
  decision_ = {};
  state_sequence_ = 0;
  clock_valid_.store(timing_.synchronized);
  configuration_publisher_->publish(configuration_);
  active_.store(true);
}
void ChassisTrajectoryTransport::deactivate()
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  active_.store(false);
  clock_valid_.store(false);
}
void ChassisTrajectoryTransport::accept(const Command & message)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!active_.load() || !admission_) {
    return;
  }
  AdmissionResult accepted{};
  if (message.operation == Command::STOP) {
    accepted = admission_->stop(message.activation_session.uuid, message.epoch, message.sequence);
  } else if (message.operation == Command::REPLACE) {
    request_ = {};
    request_.session = message.activation_session.uuid;
    request_.epoch = message.epoch;
    request_.sequence = message.sequence;
    request_.base_revision = message.base_revision;
    request_.limits_version = message.limits_version;
    request_.replace_from_ros_ns =
      message.replace_from.sec < 0 || message.replace_from.nanosec >= 1000000000U
        ? -1
        : static_cast<std::int64_t>(message.replace_from.sec) * 1000000000LL +
            message.replace_from.nanosec;
    decode_segments(message.segments, message.track_end_s, request_);
    if (const auto * view = observations_.acquire()) {
      observed_ = *view;
    }
    const ChassisAdmissionContext context{
      node_->now().nanoseconds(), steady_ns(), clock_valid_.load(), observed_.measured_stopped};
    accepted = admission_->replace(request_, context, observed_.chassis);
  } else {
    accepted.reason = AdmissionReason::geometry;
  }
  decisions_.writingSlot() = {
    message.activation_session.uuid,
    message.epoch,
    message.sequence,
    admission_->last_consumed_sequence(),
    admission_->consumed_epoch(),
    admission_->publication_generation(),
    accepted};
  decisions_.publish();
}

void ChassisTrajectoryTransport::decode_segments(
  const Command::_segments_type & segments, double track_end_s,
  ChassisTrajectoryRequest & request) noexcept
{
  request.trajectory.count = segments.size();
  request.trajectory.track_end_s = track_end_s;
  for (std::size_t i = 0; i < segments.size() && i < coordinated::kMaximumTrajectorySegments; ++i) {
    const auto & in = segments[i];
    auto & out = request.trajectory.segments[i];
    out.kind = static_cast<coordinated::PolynomialSegment::Kind>(in.kind);
    out.duration_s = in.duration_s;
    out.velocity_coefficients = {in.vx, in.vy, in.omega};
    out.steering_angle = in.steering_angle;
    out.steering_rate = in.steering_rate;
    out.steering_acceleration = in.steering_acceleration;
    auto & b = request.bounds[i];
    b.planar = in.bounds.planar;
    b.angular = in.bounds.angular;
    b.equivalent = in.bounds.equivalent;
    b.centripetal = in.bounds.centripetal;
    for (std::size_t m = 0; m < 4; ++m) {
      std::copy_n(
        in.steering_coefficients.begin() + static_cast<std::ptrdiff_t>(6 * m), 6,
        out.steering_coefficients[m].begin());
      b.modules[m].minimum_angle = in.bounds.steering_min_angle[m];
      b.modules[m].maximum_angle = in.bounds.steering_max_angle[m];
      std::copy_n(
        in.bounds.steering_derivative_bounds.begin() + static_cast<std::ptrdiff_t>(3 * m), 3,
        b.modules[m].steering_derivatives.begin());
      std::copy_n(
        in.bounds.wheel_derivative_bounds.begin() + static_cast<std::ptrdiff_t>(2 * m), 2,
        b.modules[m].wheel_derivatives.begin());
    }
  }
}

namespace
{
std::uint8_t realtime_reason(ChassisTrajectoryReason cause) noexcept
{
  using S = ChassisTrajectoryTransport::State;
  switch (cause) {
    case ChassisTrajectoryReason::none:
      return S::REASON_NONE;
    case ChassisTrajectoryReason::late:
      return S::REASON_LATE;
    case ChassisTrajectoryReason::base_changed:
      return S::REASON_BASE_CHANGED;
    case ChassisTrajectoryReason::busy:
      return S::REASON_BUSY;
    case ChassisTrajectoryReason::not_ready:
      return S::REASON_NOT_READY;
    case ChassisTrajectoryReason::stale_epoch:
      return S::REASON_EPOCH;
    case ChassisTrajectoryReason::stale_generation:
      return S::REASON_SEQUENCE;
    case ChassisTrajectoryReason::stop:
      return S::REASON_STOP_REQUESTED;
    case ChassisTrajectoryReason::clock:
      return S::REASON_CLOCK_JUMP;
    case ChassisTrajectoryReason::track_end:
      return S::REASON_TRACK_END;
    case ChassisTrajectoryReason::stop_reserve:
      return S::REASON_STOP_RESERVE;
    case ChassisTrajectoryReason::envelope_mismatch:
      return S::REASON_ENVELOPE_MISMATCH;
    default:
      return S::REASON_FAULT;
  }
}
}  // namespace

void ChassisTrajectoryTransport::fill_receipt(
  State & m, const Decision & decision, const ChassisTrajectoryStateView & view) noexcept
{
  m.last_command_session.uuid = decision.session;
  m.last_command_epoch = decision.epoch;
  m.last_sequence = decision.sequence;
  m.last_consumed_sequence =
    decision.consumed_epoch == view.progress.epoch ? decision.consumed : 0U;
  m.stop_reason = realtime_reason(view.stop_reason);
  m.reject_segment = decision.result.segment;
  m.reject_quantity = static_cast<std::uint8_t>(decision.result.quantity);
  m.reject_value = decision.result.value;
  m.reject_limit = decision.result.limit;
  m.reason = reason(decision.result.reason);
  if (decision.sequence == 0U && decision.epoch == 0U && decision.session == ChassisSession{}) {
    m.last_result = State::RESULT_NONE;
    m.reason = State::REASON_NONE;
  } else if (decision.result.reason == AdmissionReason::stop_accepted) {
    m.last_result = State::RESULT_STOP_ACCEPTED;
  } else if (decision.result.reason != AdmissionReason::accepted) {
    m.last_result = State::RESULT_REJECTED;
  } else {
    const bool matched =
      decision.session == m.activation_session.uuid && decision.epoch == view.observed_epoch &&
      decision.sequence == view.observed_sequence && decision.generation == view.receipt_generation;
    if (matched && view.observed_installed) {
      m.last_result = State::RESULT_INSTALLED;
    } else if (
      matched && view.candidate_rejection != ChassisTrajectoryReason::none &&
      view.candidate_rejection != ChassisTrajectoryReason::stale_epoch) {
      m.last_result = State::RESULT_CANCELED;
      m.reason = realtime_reason(view.candidate_rejection);
    } else if (decision.epoch != view.progress.epoch) {
      m.last_result = State::RESULT_CANCELED;
      m.reason = m.stop_reason == State::REASON_NONE ? State::REASON_EPOCH : m.stop_reason;
    } else {
      m.last_result = State::RESULT_STAGED;
    }
  }
}

const ChassisTrajectoryStateView & ChassisTrajectoryTransport::step(
  const rclcpp::Time & time, std::int64_t steady_now, bool healthy,
  const ModuleFeedbackArray & feedback, const std::array<double, 4> & rates)
{
  (void)time;
  measured_stopped_ = healthy && stopped(feedback, rates, core_config_, timing_);
  const auto & view = executor_.step(steady_now, healthy);
  observations_.writingSlot() = {view, measured_stopped_};
  observations_.publish();
  return view;
}

bool ChassisTrajectoryTransport::stopped(
  const ModuleFeedbackArray & feedback, const std::array<double, 4> & rates,
  const CoreConfig & config, const ChassisTrajectoryTiming & timing) noexcept
{
  for (std::size_t i = 0; i < feedback.size(); ++i) {
    if (
      !std::isfinite(rates[i]) || std::abs(rates[i]) > timing.stopped_steering_rate ||
      !std::isfinite(feedback[i].wheel_velocity) ||
      std::abs(feedback[i].wheel_velocity * config.wheel_radius[i]) > timing.stopped_wheel_speed) {
      return false;
    }
  }
  return true;
}
void ChassisTrajectoryTransport::publish(
  const rclcpp::Time & time, const ChassisTrajectoryStateView & view,
  const ModuleFeedbackArray & feedback, const std::array<double, 4> & rates)
{
  if (const auto * decision = decisions_.acquire()) {
    decision_ = *decision;
  }
  if (realtime_->trylock()) {
    auto & m = realtime_->msg_;
    m.snapshot_time = time;
    m.state_sequence = ++state_sequence_;
    m.activation_session.uuid = admission_config_.session;
    m.epoch = view.progress.epoch;
    m.clock_synchronized = clock_valid_.load();
    m.configuration_valid = true;
    m.configuration_id = activation_;
    m.limits_version = configuration_.limits_version;
    m.phase = view.progress.state == ChassisTrajectoryState::track      ? State::TRACK
              : view.progress.state == ChassisTrajectoryState::stopping ? State::STOPPING
              : view.progress.state == ChassisTrajectoryState::holding  ? State::HOLDING
                                                                        : State::FAULT;
    m.command_ready = active_.load() && clock_valid_.load() &&
                      (m.phase == State::HOLDING || m.phase == State::TRACK);
    m.active_sequence = view.progress.active_sequence;
    m.timeline_revision = view.progress.timeline_revision;
    m.active_epoch = view.active_epoch;
    m.staged_sequence = view.pending_sequence;
    fill_receipt(m, decision_, view);
    m.active_replace_from = rclcpp::Time(view.active_start_ros_ns);
    m.staged_replace_from = rclcpp::Time(view.pending_start_ros_ns);
    const auto phase = executor_.phase();
    m.phase_s = phase.position_s;
    m.phase_rate = phase.rate;
    m.phase_acceleration = phase.acceleration;
    m.phase_jerk = phase.jerk;
    m.track_remaining_s = executor_.track_remaining_s();
    m.reference_valid = view.reference_valid;
    m.body_twist = view.reference.velocity;
    m.body_acceleration = view.reference.acceleration;
    m.body_jerk = view.reference.jerk;
    m.steering_angle = view.reference.steering_angle;
    m.steering_rate = view.reference.steering_rate;
    m.steering_acceleration = view.reference.steering_acceleration;
    m.wheel_speed = view.reference.wheel_speed;
    m.measured_stopped = measured_stopped_;
    realtime_->unlockAndPublish();
  }
  if (joints_->trylock()) {
    auto & m = joints_->msg_;
    m.header.stamp = time;
    fill_chassis_joints(m, feedback, rates);
    joints_->unlockAndPublish();
  }
}
}  // namespace ctrl_swerve
