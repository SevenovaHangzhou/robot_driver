#include "ctrl_whole_body_rolling/whole_body_rolling_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include "robot_interfaces_qos/profiles.hpp"

namespace ctrl_whole_body_rolling
{
using Controller = WholeBodyRollingController;
using Base = Controller::Transport::State;
using UpperState = Controller::UpperState;
using namespace ctrl_rolling_trajectory;
namespace
{
std::uint8_t upper_result(RejectCode code)
{
  switch (code) {
    case RejectCode::kNone:
      return UpperState::ACCEPTED;
    case RejectCode::kLateReplace:
      return UpperState::LATE_REPLACE;
    case RejectCode::kPositionDiscontinuity:
    case RejectCode::kVelocityDiscontinuity:
      return UpperState::SPLICE_MISMATCH;
    case RejectCode::kPositionLimit:
    case RejectCode::kVelocityLimit:
    case RejectCode::kAccelerationLimit:
      return UpperState::LIMIT_EXCEEDED;
    case RejectCode::kCapacityExceeded:
    case RejectCode::kHorizonExceeded:
    case RejectCode::kInsufficientHorizon:
      return UpperState::HORIZON_EXCEEDED;
    case RejectCode::kSessionNotAccepting:
      return UpperState::NOT_ACCEPTING;
    case RejectCode::kFinalNotAtRest:
      return UpperState::FINAL_NOT_AT_REST;
    default:
      return UpperState::INVALID_BATCH;
  }
}
std::uint8_t upper_stop(StopReason reason)
{
  switch (reason) {
    case StopReason::kNone:
      return UpperState::STOP_NONE;
    case StopReason::kLowWater:
      return UpperState::STOP_BUFFER_END;
    case StopReason::kUpdateTimeout:
      return UpperState::STOP_UPDATE_TIMEOUT;
    case StopReason::kPositionGuard:
      return UpperState::STOP_POSITION_GUARD;
    case StopReason::kCompleted:
      return UpperState::STOP_COMPLETED;
    default:
      return UpperState::STOP_INTERNAL;
  }
}
}  // namespace

bool Controller::bind_sources(CallerVerifier caller, PublisherVerifier publisher)
{
  std::lock_guard<std::mutex> lock(callbacks_);
  if (active_ || !caller || !publisher) {
    return false;
  }
  caller_verifier_ = std::move(caller);
  publisher_verifier_ = std::move(publisher);
  return true;
}

bool Controller::authorized(
  const rclcpp::MessageInfo & info, std::uint8_t scope, std::uint64_t generation) const
{
  if (!active_ || !publisher_verifier_ || !generation) {
    return false;
  }
  const auto & gid = info.get_rmw_message_info().publisher_gid;
  if (
    !gid.implementation_identifier ||
    std::none_of(std::begin(gid.data), std::end(gid.data), [](auto b) { return b != 0; })) {
    return false;
  }
  try {
    return authority_.permits(publisher_verifier_(gid), scope, generation);
  } catch (const std::exception &) {
    return false;
  }
}

void Controller::manage_authority(
  const rmw_request_id_t & header, const Authority::Request & request, Authority::Response & reply)
{
  std::lock_guard<std::mutex> lock(callbacks_);
  Source source{};
  if (
    active_ && caller_verifier_ && request.operation != Authority::Request::QUERY &&
    std::any_of(std::begin(header.writer_guid), std::end(header.writer_guid), [](auto b) {
      return b != 0;
    })) {
    try {
      source = caller_verifier_(header);
    } catch (const std::exception &) {
      source = {};
    }
  }
  if (active_) {
    refresh();
  }
  const auto & state = observed_.state;
  const auto now = steady_now_ns();
  const bool fresh = active_ && state.activation_session.uuid == session_ && observed_.steady_ns &&
                     now >= observed_.steady_ns && now - observed_.steady_ns <= max_period_ns_;
  const bool upper_held = observed_.upper.state == SessionState::kHolding &&
                          observed_.upper.reference_valid && !state.upper_active_sequence &&
                          !state.upper_staged_sequence && state.upper_measured_stopped;
  const bool base_held = state.base_phase == State::HOLDING && observed_.chassis.reference_valid &&
                         !state.base_active_sequence && !state.base_staged_sequence &&
                         state.base_measured_stopped;
  const bool busy = pending_ || stopping_epoch_ || observed_.combined ||
                    (request.scope == Slot::WHOLE_BODY && state.timeline_revision);
  authority_.manage(
    request, source, {state.epoch, fresh, observed_.fault, busy, upper_held, base_held}, reply);
}

void Controller::subscribe_commands()
{
  group_ = get_node()->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  const auto node = get_node();
  authority_service_ = node->create_service<Authority>(
    "/rt/rolling/authority",
    [this](
      const std::shared_ptr<rmw_request_id_t> header, Authority::Request::SharedPtr request,
      Authority::Response::SharedPtr reply) { manage_authority(*header, *request, *reply); },
    rmw_qos_profile_services_default, group_);
  query_service_ = node->create_service<Query>(
    "/rt/rolling/upper/query_state",
    [this](Query::Request::SharedPtr request, Query::Response::SharedPtr response) {
      std::lock_guard<std::mutex> lock(callbacks_);
      if (active_) {
        refresh();
      }
      query_hold(*request, *response, steady_now_ns());
    },
    rmw_qos_profile_services_default, group_);
  upper_subscription_ = node->create_subscription<Upper>(
    "/rt/rolling/upper/command", robot_interfaces_qos::rolling_command(),
    [this](Upper::ConstSharedPtr m, const rclcpp::MessageInfo & info) { accept_upper(*m, info); },
    options);
  base_subscription_ = node->create_subscription<Transport::Command>(
    "/rt/rolling/base/command", robot_interfaces_qos::control(),
    [this](Transport::Command::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
      accept_base(*m, info);
    },
    options);
  whole_subscription_ = node->create_subscription<Whole>(
    "/rt/rolling/whole_body/command", robot_interfaces_qos::control(),
    [this](Whole::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
      accept_whole_body(*m, info);
    },
    options);
  state_publisher_ = node->create_publisher<State>(
    "/rt/rolling/whole_body/state", robot_interfaces_qos::rolling_state());
  upper_publisher_ = node->create_publisher<UpperState>(
    "/rt/rolling/upper/state", robot_interfaces_qos::rolling_state());
  base_publisher_ =
    node->create_publisher<Base>("/rt/rolling/base/state", robot_interfaces_qos::rolling_state());
  ctrl_swerve::initialize_chassis_joints(chassis_joints_);
  chassis_joints_publisher_ = node->create_publisher<sensor_msgs::msg::JointState>(
    "/rt_control/chassis/joint_states", rclcpp::SensorDataQoS());
  odometry_.header.frame_id = "odom";
  odometry_.child_frame_id = "base_footprint";
  odometry_publisher_ = node->create_publisher<nav_msgs::msg::Odometry>(
    "/rt/base/odom", robot_interfaces_qos::fast_state());
  config_publisher_ = node->create_publisher<Transport::Configuration>(
    "/rt/rolling/base/configuration", robot_interfaces_qos::latched());
  fault_publisher_ = node->create_publisher<std_msgs::msg::Bool>(
    "~/fault_stop", rclcpp::QoS(1).reliable().transient_local());
  timer_ = node->create_wall_timer(
    std::chrono::milliseconds(10), [this] { publish_state(); }, group_);
}

void Controller::snapshot(
  const rclcpp::Time & stamp, std::uint64_t now, bool upper_stopped, bool base_stopped) noexcept
{
  const auto & status = execution_.status();
  const auto & upper = status.upper;
  const auto & base = status.base;
  auto & m = rt_.state;
  m.snapshot_time = stamp;
  m.state_sequence = ++state_sequence_;
  m.activation_session.uuid = session_;
  m.generation = generation_;
  m.epoch = status.epoch;
  m.configuration_id = configuration_.configuration_id;
  m.limits_version = configuration_.limits_version;
  m.timeline_revision = status.timeline_revision;
  m.terminal_generation = status.terminal.generation;
  m.terminal_epoch = status.terminal.epoch;
  m.terminal_revision = status.terminal.revision;
  m.terminal_outcome = static_cast<std::uint8_t>(status.terminal.outcome);
  m.terminal_first_stop_side = static_cast<std::uint8_t>(status.terminal.first_stop_side);
  m.outcome = static_cast<std::uint8_t>(status.outcome);
  m.first_stop_side = static_cast<std::uint8_t>(status.first_stop_side);
  m.upper_phase = upper.fault                              ? State::FAULT
                  : upper.state == SessionState::kRunning  ? State::TRACK
                  : upper.state == SessionState::kStopping ? State::STOPPING
                                                           : State::HOLDING;
  m.upper_active_sequence = upper.active_sequence;
  m.upper_staged_sequence = upper.staged_sequence;
  m.upper_phase_s = static_cast<double>(upper.phase_ns) * 1e-9;
  m.upper_final = status.upper_final;
  m.upper_completed = status.upper_final && upper.planned_completion;
  m.upper_measured_stopped = upper_stopped;
  rt_.chassis = execution_.base().state();
  rt_.phase = execution_.base().executor().phase();
  rt_.remaining = execution_.base().executor().track_remaining_s();
  m.base_phase = static_cast<std::uint8_t>(base.phase);
  m.base_active_sequence = base.active_sequence;
  m.base_staged_sequence = rt_.chassis.pending_sequence;
  m.base_phase_s = rt_.phase.position_s;
  m.base_final = status.base_final;
  m.base_completed = base.planned_completion && m.base_phase == State::HOLDING && status.base_final;
  m.base_measured_stopped = base_stopped;
  rt_.steady_ns = now;
  rt_.desired = execution_.upper().desired();
  rt_.upper = upper;
  rt_.fault = status.outcome == WholeBodyOutcome::fault;
  const bool idle = m.upper_phase == State::HOLDING && m.base_phase == State::HOLDING &&
                    !m.upper_staged_sequence && !m.base_staged_sequence;
  const bool settled = idle && upper_stopped && base_stopped && !rt_.fault;
  // Invalidation clears the revision immediately. Keep ownership through braking and
  // release once, so subsequent measurement noise cannot resurrect a finished round.
  if (m.timeline_revision) {
    rt_.combined = status.combined;
  } else if (settled) {
    rt_.combined = false;
  }
  rt_.ready = !rt_.fault && (m.timeline_revision || settled);
  m.command_ready = rt_.ready && timing_.synchronized && (!m.timeline_revision || rt_.combined);
  observations_.writingSlot() = rt_;
  observations_.publish();
}

void Controller::refresh()
{
  const auto * view = observations_.acquire();
  if (!view) {
    return;
  }
  const auto previous_epoch = observed_.state.epoch;
  observed_ = *view;
  if (pending_ && observed_.ticket == pending_) {
    if (pending_upper_) {
      upper_admission_.acknowledge(observed_.installed);
    }
    if (pending_base_ && !observed_.installed) {
      base_admission_->cancel_proposed();
    }
    auto & receipt = receipts_[static_cast<std::size_t>(pending_scope_)];
    if (receipt.sequence == pending_sequence_ && receipt.result == Base::RESULT_STAGED) {
      receipt.result = observed_.installed ? Base::RESULT_INSTALLED : Base::RESULT_CANCELED;
      if (!observed_.installed) {
        receipt.reason = Base::REASON_LATE;
      }
    }
    pending_ = 0;
  }
  if (previous_epoch && previous_epoch != observed_.state.epoch) {
    stopping_epoch_ = 0;
    // M-09 sequence numbers span the activation, including normal round boundaries.
    receipts_[static_cast<std::size_t>(Scope::base)].consumed = 0;
    receipts_[static_cast<std::size_t>(Scope::whole)].consumed = 0;
  }
}

void Controller::query_hold(
  const Query::Request & request, Query::Response & reply, std::uint64_t now)
{
  reply = Query::Response{};
  reply.message = "current stationary command unavailable";
  const auto & view = observed_;
  if (
    request.time.sec != 0 || request.time.nanosec != 0 || !active_ || pending_ || stopping_epoch_ ||
    !view.ready || view.combined || view.state.generation != generation_ || !view.steady_ns ||
    now < view.steady_ns || now - view.steady_ns > max_period_ns_ ||
    view.upper.state != SessionState::kHolding || !view.upper.reference_valid ||
    view.upper.staged_sequence || !view.state.upper_measured_stopped) {
    return;
  }
  for (std::size_t i = 0; i < kAxisCount; ++i) {
    if (
      !std::isfinite(view.desired.positions[i]) || view.desired.velocities[i] != 0.0 ||
      view.desired.accelerations[i] != 0.0) {
      return;
    }
  }
  reply.name = upper_joints_;
  reply.position.assign(view.desired.positions.begin(), view.desired.positions.end());
  reply.velocity.assign(kAxisCount, 0.0);
  reply.acceleration.assign(kAxisCount, 0.0);
  reply.message = "current stationary command";
  reply.success = true;
}

void Controller::accept_upper(const Upper & message, const rclcpp::MessageInfo & info)
{
  std::lock_guard<std::mutex> lock(callbacks_);
  if (
    message.activation_session.uuid != session_ ||
    !authorized(info, Slot::UPPER, message.generation)) {
    return;
  }
  refresh();
  // Validate the activation before translating to the coordinator's current motion epoch.
  // Foreign and replayed packets cannot overwrite a newer installation receipt.
  const auto & receipt = receipts_[static_cast<std::size_t>(Scope::upper)];
  if (message.epoch != generation_ || message.sequence <= receipt.consumed) {
    return;
  }
  Whole m;
  m.activation_session = message.activation_session;
  m.generation = message.generation;
  m.epoch = observed_.state.epoch;
  m.sequence = message.sequence;
  m.operation = Whole::REPLACE;
  m.replace_from = message.replace_from;
  m.upper_present = true;
  m.upper_final = message.final;
  m.upper_points = message.points;
  accept(m, Scope::upper, get_node()->now().nanoseconds(), steady_now_ns(), message.generation);
}

void Controller::accept_base(const Transport::Command & message, const rclcpp::MessageInfo & info)
{
  std::lock_guard<std::mutex> lock(callbacks_);
  if (!authorized(info, Slot::BASE, message.generation)) {
    return;
  }
  refresh();
  Whole m;
  m.activation_session = message.activation_session;
  m.generation = message.generation;
  m.epoch = message.epoch;
  m.sequence = message.sequence;
  m.operation = message.operation;
  m.replace_from = message.replace_from;
  m.base_revision = message.base_revision;
  m.base_present = m.operation == Whole::REPLACE;
  m.base_final = m.base_present;
  m.base_segments = message.segments;
  m.base_limits_version = message.limits_version;
  m.base_track_end_s = message.track_end_s;
  accept(m, Scope::base, get_node()->now().nanoseconds(), steady_now_ns(), message.generation);
}

void Controller::accept_whole_body(const Whole & message, const rclcpp::MessageInfo & info)
{
  std::lock_guard<std::mutex> lock(callbacks_);
  if (!authorized(info, Slot::WHOLE_BODY, message.generation)) {
    return;
  }
  refresh();
  accept(
    message, Scope::whole, get_node()->now().nanoseconds(), steady_now_ns(), message.generation);
}

void Controller::accept(
  const Whole & m, Scope scope, std::int64_t ros, std::uint64_t now, std::uint64_t grant_generation)
{
  const auto & state = observed_.state;
  auto & receipt = receipts_[static_cast<std::size_t>(scope)];
  // Even a foreign request has its own receipt. Only consume a valid, new sequence.
  receipt.session = m.activation_session.uuid;
  receipt.generation = m.generation;
  receipt.epoch = m.epoch;
  if (scope == Scope::base) {
    base_decision_ = {};
  }
  const auto reject = [&](std::uint8_t reason) {
    receipt.sequence = m.sequence;
    receipt.result = Base::RESULT_REJECTED;
    receipt.reason = scope == Scope::upper ? UpperState::NOT_ACCEPTING : reason;
  };
  if (
    m.activation_session.uuid != session_ ||
    m.generation != (grant_generation ? grant_generation : generation_)) {
    return reject(Base::REASON_SESSION);
  }
  if (!m.epoch || m.epoch != state.epoch) {
    return reject(Base::REASON_EPOCH);
  }
  if (!m.sequence || m.sequence <= receipt.consumed) {
    return reject(Base::REASON_SEQUENCE);
  }
  receipt.sequence = receipt.consumed = m.sequence;
  receipt.result = Base::RESULT_STAGED;
  receipt.reason = Base::REASON_NONE;
  const bool whole = scope == Scope::whole;
  if (
    (!whole && observed_.combined) || (whole && state.timeline_revision && !observed_.combined) ||
    (pending_ && whole != (pending_scope_ == Scope::whole))) {
    return reject(Base::REASON_BUSY);
  }
  if (m.operation == Whole::STOP) {
    // A linked stop already advanced the public epoch. Do not set a new admission
    // fence while that stop is braking: no further epoch transition is due.
    const bool braking = !state.timeline_revision && (state.upper_phase == State::STOPPING ||
                                                      state.base_phase == State::STOPPING);
    if (!stopping_epoch_ && !braking && !observed_.fault) {
      stopping_epoch_ = m.epoch;
      stops_.writingSlot() = {m.epoch, whole, m.generation};
      stops_.publish();
    }
    receipt.result = Base::RESULT_STOP_ACCEPTED;
    return;
  }
  if (m.operation != Whole::REPLACE) {
    return reject(Base::REASON_OPERATION);
  }
  if (pending_ || stopping_epoch_) {
    return reject(Base::REASON_BUSY);
  }
  if (
    !observed_.ready || now < observed_.steady_ns ||
    now - observed_.steady_ns > static_cast<std::uint64_t>(base_config_.max_state_age_ns)) {
    return reject(Base::REASON_NOT_READY);
  }
  if (m.base_present && !timing_.synchronized) {
    return reject(Base::REASON_CLOCK_UNCONFIRMED);
  }
  if (whole && m.base_revision != state.timeline_revision) {
    return reject(Base::REASON_BASE_CHANGED);
  }
  if (
    (!m.upper_present && !m.base_present) ||
    (whole && !m.upper_present &&
     (!state.timeline_revision || !state.upper_final || !m.upper_final ||
      !m.upper_points.empty())) ||
    (whole && !m.base_present &&
     (!state.timeline_revision || !state.base_final || !m.base_final || !m.base_segments.empty() ||
      m.base_track_end_s != 0.0 || m.base_limits_version)) ||
    (whole && state.timeline_revision &&
     ((m.upper_present && state.upper_completed) ||
      (m.base_present && (state.base_completed || state.base_phase == State::STOPPING))))) {
    return reject(Base::REASON_GEOMETRY);
  }
  auto & frame = candidates_.writingSlot();
  auto & candidate = frame.candidate;
  candidate = {};
  candidate.identity = {session_, generation_, m.epoch, m.sequence, state.timeline_revision};
  candidate.independent = !whole;
  candidate.grant_generation = m.generation;
  candidate.upper_present = m.upper_present;
  candidate.base_present = m.base_present;
  candidate.upper_preserved = !m.upper_present;
  candidate.base_preserved = !m.base_present;
  candidate.upper_final = m.upper_final;
  candidate.base_final = m.base_final;
  if (m.upper_present) {
    if (observed_.upper.state == SessionState::kHolding) {
      JointPoint anchor{};
      anchor.positions = observed_.desired.positions;
      if (!upper_admission_.reset(anchor)) {
        return reject(Base::REASON_NOT_READY);
      }
    }
    const auto accepted = upper_admission_.accept_points(
      m.epoch, m.sequence, m.replace_from, m.upper_final, m.upper_points, ros, now, state.epoch,
      true);
    if (!accepted.accepted) {
      if (scope == Scope::upper) {
        receipt.result = Base::RESULT_REJECTED;
        receipt.reason = upper_result(accepted.reason);
        return;
      }
      return reject(
        accepted.reason == RejectCode::kLateReplace ? Base::REASON_LATE_LEAD
        : accepted.reason == RejectCode::kPositionDiscontinuity ||
            accepted.reason == RejectCode::kVelocityDiscontinuity
          ? Base::REASON_CONTINUITY
        : accepted.reason == RejectCode::kInvalidShape ? Base::REASON_GEOMETRY
                                                       : Base::REASON_LIMIT);
    }
    copyTrajectoryImageEffective(accepted.image, frame.upper_image);
  }
  if (m.base_present) {
    ctrl_swerve::ChassisTrajectoryRequest request{};
    request.session = session_;
    request.epoch = observed_.chassis.progress.epoch;
    request.sequence = m.sequence;
    request.base_revision = whole ? observed_.chassis.progress.timeline_revision : m.base_revision;
    request.limits_version = m.base_limits_version;
    request.replace_from_ros_ns =
      m.replace_from.sec < 0 || m.replace_from.nanosec >= 1'000'000'000U
        ? -1
        : static_cast<std::int64_t>(m.replace_from.sec) * 1'000'000'000LL + m.replace_from.nanosec;
    Transport::decode_segments(m.base_segments, m.base_track_end_s, request);
    // refresh() pinned both engines before the shared clock sample. Only the
    // progress fences may consult subsequent RT ticks during this transaction.
    const auto result = base_admission_->replace(
      request,
      {ros, static_cast<std::int64_t>(now), timing_.synchronized, state.base_measured_stopped,
       m.epoch, whole},
      observed_.chassis, false);
    const Transport::Decision decision{session_,      request.epoch,
                                       m.sequence,    receipt.consumed,
                                       request.epoch, base_admission_->publication_generation(),
                                       result};
    if (scope == Scope::base) {
      base_decision_ = decision;
    }
    if (result.reason != ctrl_swerve::AdmissionReason::accepted) {
      if (m.upper_present) {
        upper_admission_.acknowledge(false);
      }
      Base diagnostic;
      Transport::fill_receipt(diagnostic, decision, observed_.chassis);
      return reject(diagnostic.reason);
    }
    frame.base_image = base_admission_->proposed_image();
  }
  pending_scope_ = scope;
  pending_sequence_ = m.sequence;
  pending_upper_ = m.upper_present;
  pending_base_ = m.base_present;
  pending_ = frame.ticket = ++ticket_;
  candidates_.publish();
}

void Controller::publish_state()
{
  std::lock_guard<std::mutex> lock(callbacks_);
  if (!active_) {
    return;
  }
  refresh();
  auto m = observed_.state;
  if (m.state_sequence == published_) {
    return;
  }
  published_ = m.state_sequence;
  if (!configuration_sent_) {
    config_publisher_->publish(configuration_);
    configuration_sent_ = true;
  }
  const auto & receipt = receipts_[static_cast<std::size_t>(Scope::whole)];
  m.last_command_session.uuid = receipt.session;
  m.last_command_generation = receipt.generation;
  m.last_command_epoch = receipt.epoch;
  m.last_sequence = receipt.sequence;
  m.last_consumed_sequence = receipt.consumed;
  m.last_result = receipt.result;
  m.reason = receipt.reason;
  const bool whole_granted =
    authority_.upper().scope == Slot::WHOLE_BODY && authority_.base().scope == Slot::WHOLE_BODY;
  m.generation = whole_granted ? authority_.upper().generation : 0U;
  m.command_ready = whole_granted && m.command_ready && !pending_ && !stopping_epoch_;
  if (!observed_.combined) {
    m.timeline_revision = 0;
  }
  state_publisher_->publish(m);
  const auto & u = receipts_[static_cast<std::size_t>(Scope::upper)];
  UpperState upper;
  upper.activation_session = m.activation_session;
  upper.generation = authority_.upper().scope == Slot::UPPER ? authority_.upper().generation : 0U;
  upper.epoch = static_cast<std::uint32_t>(generation_);
  upper.state = observed_.upper.state == SessionState::kPriming ? UpperState::STARTING
                : m.upper_phase == State::TRACK                 ? UpperState::RUNNING
                : m.upper_phase == State::STOPPING              ? UpperState::STOPPING
                                                                : UpperState::HOLDING;
  upper.last_sequence = u.sequence;
  upper.last_result = u.result == Base::RESULT_REJECTED ? u.reason
                      : u.result == Base::RESULT_INSTALLED || !u.sequence
                        ? UpperState::ACCEPTED
                        : UpperState::NOT_ACCEPTING;
  upper.stop_reason =
    observed_.upper.fault ? UpperState::STOP_FAULT : upper_stop(observed_.upper.stop_reason);
  // R-OUT-07 has no STAGED value. Await the RT decision before reporting this sequence.
  if (u.result != Base::RESULT_STAGED) {
    upper_publisher_->publish(upper);
  }
  const auto & view = observed_.chassis;
  Base base;
  base.snapshot_time = m.snapshot_time;
  base.state_sequence = m.state_sequence;
  base.activation_session = m.activation_session;
  base.epoch = m.epoch;
  base.clock_synchronized = timing_.synchronized;
  base.configuration_valid = true;
  base.configuration_id = generation_;
  base.limits_version = configuration_.limits_version;
  base.authority_required = true;
  base.generation = authority_.base().scope == Slot::BASE ? authority_.base().generation : 0U;
  base.whole_body_active =
    whole_granted || observed_.combined || (pending_ && pending_scope_ == Scope::whole);
  // A staged independent edit may still be canceled by its sender. Do not turn that
  // ordinary installation wait into a loss of chassis readiness for the gateway.
  base.command_ready = base.generation && observed_.ready && timing_.synchronized &&
                       !base.whole_body_active && !stopping_epoch_ &&
                       m.base_phase != State::STOPPING && m.base_phase != State::FAULT;
  base.phase = m.base_phase == State::TRACK      ? Base::TRACK
               : m.base_phase == State::STOPPING ? Base::STOPPING
               : m.base_phase == State::FAULT    ? Base::FAULT
                                                 : Base::HOLDING;
  base.timeline_revision = view.progress.timeline_revision;
  base.active_sequence = m.base_active_sequence;
  base.staged_sequence = m.base_staged_sequence;
  base.active_epoch = view.active_epoch ? observed_.base_command_epoch : 0U;
  base.active_replace_from = rclcpp::Time(view.active_start_ros_ns);
  base.staged_replace_from = rclcpp::Time(view.pending_start_ros_ns);
  base.phase_s = m.base_phase_s;
  base.phase_rate = observed_.phase.rate;
  base.phase_acceleration = observed_.phase.acceleration;
  base.phase_jerk = observed_.phase.jerk;
  base.track_remaining_s = observed_.remaining;
  base.reference_valid = view.reference_valid;
  base.body_twist = view.reference.velocity;
  base.body_acceleration = view.reference.acceleration;
  base.body_jerk = view.reference.jerk;
  base.steering_angle = view.reference.steering_angle;
  base.steering_rate = view.reference.steering_rate;
  base.steering_acceleration = view.reference.steering_acceleration;
  base.wheel_speed = view.reference.wheel_speed;
  base.measured_stopped = m.base_measured_stopped;
  Transport::fill_receipt(base, base_decision_, view);
  const auto & b = receipts_[static_cast<std::size_t>(Scope::base)];
  // R-OUT-33 reports N-08 decisions only. The executor's local epoch may differ
  // from the wire epoch after upper-only rounds or a combined planned stop.
  base.last_command_session.uuid = b.session;
  base.last_command_generation = b.generation;
  base.last_command_epoch = b.epoch;
  base.last_sequence = b.sequence;
  base.last_consumed_sequence = b.consumed;
  base.last_result = b.result;
  base.reason = b.reason;
  base_publisher_->publish(base);
  // Never stamp an old pose or a commanded wheel reference as a fresh measurement.
  if (observed_.feedback_valid) {
    chassis_joints_.header.stamp = m.snapshot_time;
    ctrl_swerve::fill_chassis_joints(chassis_joints_, observed_.feedback, observed_.steering_rates);
    chassis_joints_publisher_->publish(chassis_joints_);
    if (observed_.output.valid_modules > 0) {
      odometry_.header.stamp = m.snapshot_time;
      ctrl_swerve::fill_chassis_odometry(odometry_, observed_.output, covariances_);
      odometry_publisher_->publish(odometry_);
    }
  }
  std_msgs::msg::Bool fault;
  fault.data = observed_.fault;
  fault_publisher_->publish(fault);
}
}  // namespace ctrl_whole_body_rolling
