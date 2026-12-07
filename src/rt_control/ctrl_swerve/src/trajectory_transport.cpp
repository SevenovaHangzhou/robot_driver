#include "ctrl_swerve/trajectory_transport.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_swerve
{
namespace
{
std::int64_t monotonic_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
bool positive(double x) { return std::isfinite(x) && x > 0.0; }
std::int64_t message_ns(const builtin_interfaces::msg::Time & time)
{
  if (time.sec < 0 || time.nanosec >= 1000000000U) { return -1; }
  return static_cast<std::int64_t>(time.sec) * 1000000000LL + time.nanosec;
}
}
TrajectoryTransport::TrajectoryTransport(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const CoreConfig & config,
  const TrajectoryTiming & timing)
: node_(node), config_(config), timing_(timing)
{
  if (!positive(timing.minimum_lead_s) || !std::isfinite(timing.clock_error_bound_s) ||
    timing.clock_error_bound_s < 0.0 || timing.minimum_lead_s <= timing.clock_error_bound_s ||
    !positive(timing.clock_jump_tolerance_s) || !positive(timing.stopped_steering_rate) ||
    !positive(timing.stopped_wheel_speed) || !positive(timing.feedback_max_age_s) ||
    !coordinated::valid_limits(coordinated_limits(config)))
  { throw std::invalid_argument("Trajectory timing, stopping observations and finite limits required"); }
  if (!wheel_jerk_capability_sufficient(config)) {
    throw std::invalid_argument("Trajectory limits exceed the finite max_wheel_jerk capability");
  }
  geometry_ = coordinated_geometry(config);
  limits_ = coordinated_limits(config);
  auto & capability = base_state_.configuration;
  for (std::size_t i = 0; i < 4; ++i) {
    capability.module_x[i] = config.locations[i].x;
    capability.module_y[i] = config.locations[i].y;
    capability.wheel_radius[i] = config.wheel_radius[i];
    capability.steering_min[i] = config.steering_min[i] + config.steering_limit_margin[i];
    capability.steering_max[i] = config.steering_max[i] - config.steering_limit_margin[i];
    capability.max_steering_rate[i] = limits_.modules[i].steering_speed;
    capability.max_steering_acceleration[i] = limits_.modules[i].steering_acceleration;
    capability.max_steering_jerk[i] = limits_.modules[i].steering_jerk;
    capability.max_wheel_speed[i] = limits_.modules[i].wheel_speed;
    capability.max_wheel_acceleration[i] = limits_.modules[i].wheel_acceleration;
    capability.max_steering_braking_acceleration[i] =
      limits_.modules[i].steering_braking_acceleration;
    capability.max_steering_braking_jerk[i] = limits_.modules[i].steering_braking_jerk;
  }
  capability.max_linear_speed = limits_.linear_speed;
  capability.max_angular_speed = limits_.angular_speed;
  capability.max_linear_acceleration = limits_.linear_acceleration;
  capability.max_angular_acceleration = limits_.angular_acceleration;
  capability.max_equivalent_jerk = limits_.equivalent_jerk;
  capability.max_linear_deceleration = limits_.linear_deceleration;
  capability.max_braking_jerk = limits_.braking_jerk;
  capability.max_centripetal_acceleration = limits_.centripetal_acceleration;
  capability.minimum_lead_s = timing.minimum_lead_s;
  capability.clock_error_bound_s = timing.clock_error_bound_s;
  capability.clock_jump_tolerance_s = timing.clock_jump_tolerance_s;
  capability.feedback_max_age_s = timing.feedback_max_age_s;
  capability.stopped_wheel_speed = timing.stopped_wheel_speed;
  capability.stopped_steering_rate = timing.stopped_steering_rate;
  capability.max_update_period_s = config.max_update_period;
  base_state_.configuration_valid = true;
  base_state_.clock_error_bound_s = timing.clock_error_bound_s;
  executor_ = std::make_unique<coordinated::TrajectoryExecutor>(
    geometry_, limits_, config.max_update_period);
  publisher_ = node_->create_publisher<State>(
    "/rt/base/trajectory/state", robot_interfaces_qos::rolling_state());
  realtime_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(publisher_);
}
TrajectoryTransport::~TrajectoryTransport() { deactivate(); }
void TrajectoryTransport::activate(const std::array<double, 4> & angles)
{
  std::lock_guard<std::mutex> guard(command_mutex_);
  std::random_device random;
  for (auto & byte : base_state_.activation_session.uuid) {
    byte = static_cast<std::uint8_t>(random());
  }
  base_state_.activation_session.uuid[6] =
    static_cast<std::uint8_t>((base_state_.activation_session.uuid[6] & 0x0FU) | 0x40U);
  base_state_.activation_session.uuid[8] =
    static_cast<std::uint8_t>((base_state_.activation_session.uuid[8] & 0x3FU) | 0x80U);
  executor_->activate(angles);
  received_epoch_ = executor_->epoch();
  received_sequence_ = 0;
  receipt_.writeFromNonRT(Receipt{});
  command_ready_.store(false);
  published_epoch_.store(0);
  previous_steady_ns_ = monotonic_ns();
  previous_ros_ns_ = node_->now().nanoseconds();
  clock_baseline_offset_ns_ = previous_ros_ns_ - previous_steady_ns_;
  state_sequence_ = 0;
  publish_elapsed_s_ = 0.0;
  clock_valid_.store(timing_.clock_synchronized);
  base_state_.clock_synchronized = timing_.clock_synchronized;
  base_state_.epoch = received_epoch_;
  base_state_.phase = State::HOLDING;
  base_state_.reference_valid = true;
  base_state_.steering_angle = angles;
  realtime_publisher_->msg_ = base_state_;
  enabled_.store(true);
  subscription_ = node_->create_subscription<Command>(
    "/rt/base/trajectory/command", robot_interfaces_qos::control(),
    [this](Command::ConstSharedPtr command) { accept(*command); });
}
void TrajectoryTransport::deactivate()
{
  std::lock_guard<std::mutex> guard(command_mutex_);
  enabled_.store(false);
  command_ready_.store(false);
  subscription_.reset();
  if (executor_) { executor_->deactivate(); }
}
void TrajectoryTransport::reject(const Command & command, coordinated::RejectReason reason)
{
  receipt_.writeFromNonRT({command.activation_session, command.epoch, command.sequence,
    received_sequence_, State::RESULT_REJECTED, static_cast<std::uint8_t>(reason)});
}
void TrajectoryTransport::accept(const Command & command)
{
  std::lock_guard<std::mutex> guard(command_mutex_);
  using Reason = coordinated::RejectReason;
  if (!enabled_.load()) { return; }
  if (command.activation_session != base_state_.activation_session) {
    reject(command, Reason::session); return;
  }
  const auto epoch = executor_->epoch();
  if (command.epoch != epoch) { reject(command, Reason::epoch); return; }
  if (received_epoch_ != epoch) { received_epoch_ = epoch; received_sequence_ = 0; }
  if (command.sequence == 0 || command.sequence <= received_sequence_) {
    reject(command, Reason::sequence); return;
  }
  received_sequence_ = command.sequence;
  if (command.operation == Command::STOP) {
    executor_->request_stop(command.epoch, command.sequence);
    receipt_.writeFromNonRT({command.activation_session, command.epoch, command.sequence,
      received_sequence_, State::RESULT_STOP_ACCEPTED, State::REASON_NONE});
    return;
  }
  if (command.operation != Command::REPLACE) { reject(command, Reason::operation); return; }
  if (!clock_valid_.load()) { reject(command, Reason::clock_unconfirmed); return; }
  if (!command_ready_.load() || published_epoch_.load() != epoch) {
    reject(command, Reason::not_ready); return;
  }
  const auto ros_now = node_->now().nanoseconds();
  const auto steady_now = monotonic_ns();
  const auto start = message_ns(command.replace_from);
  const auto deadline = message_ns(command.valid_until);
  const long double lead = static_cast<long double>(start) - ros_now;
  if (start < 0 || lead < timing_.minimum_lead_s * 1e9L) {
    reject(command, Reason::late); return;
  }
  if (deadline <= start || command.track_end_s <= config_.max_update_period ||
    !std::isfinite(command.track_end_s)) { reject(command, Reason::expired); return; }
  if (command.segments.empty() || command.segments.size() > coordinated::kMaximumTrajectorySegments) {
    reject(command, Reason::geometry); return;
  }
  coordinated::TrajectoryCommand request;
  request.epoch = command.epoch;
  request.sequence = command.sequence;
  request.base_sequence = command.base_active_sequence;
  const long double local_start = static_cast<long double>(steady_now) + start - ros_now;
  const long double local_deadline = static_cast<long double>(steady_now) + deadline - ros_now -
    timing_.clock_error_bound_s * 1e9L;
  if (local_start > std::numeric_limits<std::int64_t>::max() ||
    local_deadline > std::numeric_limits<std::int64_t>::max())
  { reject(command, Reason::expired); return; }
  if (local_deadline - config_.max_update_period * 1e9L <= local_start) {
    reject(command, Reason::expired); return;
  }
  request.start_ns = static_cast<std::int64_t>(local_start);
  request.deadline_ns = static_cast<std::int64_t>(local_deadline);
  request.original_start_ros_ns = start;
  request.original_deadline_ros_ns = deadline;
  request.request.count = command.segments.size();
  request.request.track_end_s = command.track_end_s;
  using Segment = robot_system_interfaces::msg::SwerveTrajectorySegment;
  for (std::size_t i = 0; i < command.segments.size(); ++i) {
    const auto & from = command.segments[i];
    auto & to = request.request.segments[i];
    if (from.kind != Segment::MOTION && from.kind != Segment::STEER) {
      reject(command, Reason::geometry); return;
    }
    to.kind = from.kind == Segment::STEER ? coordinated::PolynomialSegment::Kind::steer :
      coordinated::PolynomialSegment::Kind::motion;
    to.duration_s = from.duration_s;
    to.velocity_coefficients = {from.vx, from.vy, from.omega};
    to.steering_angle = from.steering_angle;
    to.steering_rate = from.steering_rate;
    to.steering_acceleration = from.steering_acceleration;
    for (std::size_t module = 0; module < 4; ++module) {
      for (std::size_t k = 0; k < 6; ++k) {
        to.steering_coefficients[module][k] = from.steering_coefficients[6 * module + k];
      }
    }
  }
  if (!executor_->submit(request)) { reject(command, Reason::busy); }
  else {
    receipt_.writeFromNonRT({command.activation_session, command.epoch, command.sequence,
      received_sequence_, State::RESULT_VALIDATING, State::REASON_NONE});
  }
}
const coordinated::ExecutorState & TrajectoryTransport::step(
  std::int64_t steady_ns, std::int64_t ros_ns, bool healthy,
  const ModuleFeedbackArray & feedback, const std::array<double, 4> & observed_rates) noexcept
{
  const long double difference = (static_cast<long double>(ros_ns) - previous_ros_ns_) -
    (static_cast<long double>(steady_ns) - previous_steady_ns_);
  const long double drift = static_cast<long double>(ros_ns) - steady_ns - clock_baseline_offset_ns_;
  if (std::abs(difference) > timing_.clock_jump_tolerance_s * 1e9L ||
    std::abs(drift) > timing_.clock_jump_tolerance_s * 1e9L)
  {
    clock_valid_.store(false);
  }
  previous_steady_ns_ = steady_ns;
  previous_ros_ns_ = ros_ns;
  snapshot_ = executor_->step(
    steady_ns, healthy, clock_valid_.load(), healthy && measured_stopped(feedback, observed_rates));
  return snapshot_;
}
bool TrajectoryTransport::measured_stopped(
  const ModuleFeedbackArray & feedback, const std::array<double, 4> & observed_rates) const noexcept
{
  for (std::size_t i = 0; i < 4; ++i) {
    if (!feedback[i].valid || !feedback[i].encoder_valid || !std::isfinite(observed_rates[i]) ||
      std::abs(observed_rates[i]) > timing_.stopped_steering_rate ||
      !std::isfinite(feedback[i].wheel_velocity) ||
      std::abs(feedback[i].wheel_velocity * config_.wheel_radius[i]) > timing_.stopped_wheel_speed)
    { return false; }
  }
  return true;
}
void TrajectoryTransport::publish(
  const rclcpp::Time & stamp, double dt, const ModuleFeedbackArray & feedback,
  const std::array<double, 4> & observed_rates, bool healthy)
{
  publish_elapsed_s_ += std::isfinite(dt) && dt > 0.0 ? dt : 0.0;
  if (publish_elapsed_s_ < 0.02 || !realtime_publisher_->trylock()) { return; }
  publish_elapsed_s_ = std::fmod(publish_elapsed_s_, 0.02);
  auto & message = realtime_publisher_->msg_;
  message.snapshot_time = stamp;
  message.state_sequence = ++state_sequence_;
  message.epoch = snapshot_.epoch;
  message.phase = static_cast<std::uint8_t>(snapshot_.phase);
  message.clock_synchronized = clock_valid_.load();
  message.command_ready = healthy && message.clock_synchronized &&
    (snapshot_.phase == coordinated::ExecutionPhase::holding ||
    snapshot_.phase == coordinated::ExecutionPhase::track);
  message.active_epoch = snapshot_.active_epoch;
  message.active_sequence = snapshot_.active_sequence;
  message.inflight_sequence = executor_->inflight_sequence();
  message.staged_sequence = snapshot_.staged_sequence;
  message.last_consumed_sequence = snapshot_.last_consumed_sequence;
  message.last_command_session = base_state_.activation_session;
  message.last_command_epoch = snapshot_.last_epoch;
  message.last_sequence = snapshot_.last_sequence;
  message.last_result = static_cast<std::uint8_t>(snapshot_.result);
  message.reason = static_cast<std::uint8_t>(snapshot_.reason);
  const auto receipt = *receipt_.readFromRT();
  if (receipt.session == base_state_.activation_session && receipt.epoch == snapshot_.epoch) {
    message.last_consumed_sequence = std::max(message.last_consumed_sequence, receipt.consumed);
  }
  if (receipt.sequence != 0 && (receipt.result != State::RESULT_VALIDATING ||
    receipt.epoch != snapshot_.last_epoch || receipt.sequence != snapshot_.last_sequence))
  {
    message.last_command_session = receipt.session;
    message.last_command_epoch = receipt.epoch;
    message.last_sequence = receipt.sequence;
    message.last_result = receipt.result;
    message.reason = receipt.reason;
    if (receipt.result == State::RESULT_STOP_ACCEPTED && snapshot_.epoch <= receipt.epoch) {
      message.last_result = State::RESULT_VALIDATING;
    }
  }
  message.stop_reason = static_cast<std::uint8_t>(snapshot_.stop_reason);
  auto ros_time = [](std::int64_t time) {
    return time == 0 ? builtin_interfaces::msg::Time{} :
      static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(time, RCL_ROS_TIME));
  };
  message.active_replace_from = ros_time(snapshot_.active_start_ros_ns);
  message.active_valid_until = ros_time(snapshot_.active_deadline_ros_ns);
  message.staged_replace_from = ros_time(snapshot_.staged_start_ros_ns);
  message.staged_valid_until = ros_time(snapshot_.staged_deadline_ros_ns);
  message.phase_s = snapshot_.motion.position_s;
  message.phase_rate = snapshot_.motion.rate;
  message.phase_acceleration = snapshot_.motion.acceleration;
  message.phase_jerk = snapshot_.motion.jerk;
  message.track_remaining_s = snapshot_.track_remaining_s;
  message.authorization_remaining_s = snapshot_.authorization_remaining_s;
  message.reference_valid = healthy && snapshot_.reference_valid;
  message.body_twist = snapshot_.reference.velocity;
  message.body_acceleration = snapshot_.reference.acceleration;
  message.body_jerk = snapshot_.reference.jerk;
  message.steering_angle = snapshot_.reference.steering_angle;
  message.steering_rate = snapshot_.reference.steering_rate;
  message.steering_acceleration = snapshot_.reference.steering_acceleration;
  message.wheel_speed = snapshot_.reference.wheel_speed;
  message.measured_stopped = healthy && measured_stopped(feedback, observed_rates);
  message.command_ready = message.command_ready &&
    (snapshot_.phase != coordinated::ExecutionPhase::holding || message.measured_stopped);
  command_ready_.store(message.command_ready);
  published_epoch_.store(snapshot_.epoch);
  realtime_publisher_->unlockAndPublish();
}
}  // namespace ctrl_swerve
