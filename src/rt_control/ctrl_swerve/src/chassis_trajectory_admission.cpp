#include "ctrl_swerve/chassis_trajectory_admission.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace ctrl_swerve
{
namespace
{
AdmissionResult result(AdmissionReason reason)
{
  return {reason, 255U, AdmissionQuantity::none, 0.0, 0.0};
}
bool same_progress(const ChassisTrajectoryProgress & a, const ChassisTrajectoryProgress & b)
{
  return a.epoch == b.epoch && a.timeline_revision == b.timeline_revision &&
         (a.state == ChassisTrajectoryState::track || a.state == ChassisTrajectoryState::holding);
}
bool close_enough(std::int64_t a, std::int64_t b, std::int64_t tolerance) noexcept
{
  if (tolerance < 0) {
    return false;
  }
  const std::int64_t difference = a >= b ? a - b : b - a;
  return difference <= tolerance;
}
bool subtract_ns(std::int64_t minuend, std::int64_t subtrahend, std::int64_t & result) noexcept
{
  if (
    (subtrahend > 0 && minuend < std::numeric_limits<std::int64_t>::min() + subtrahend) ||
    (subtrahend < 0 && minuend > std::numeric_limits<std::int64_t>::max() + subtrahend)) {
    return false;
  }
  result = minuend - subtrahend;
  return true;
}
}  // namespace

std::uint64_t chassis_limits_version(
  const coordinated::Geometry & geometry, const coordinated::Limits & limits) noexcept
{
  static_assert(sizeof(double) == sizeof(std::uint64_t) && std::numeric_limits<double>::is_iec559);
  std::uint64_t hash = 14695981039346656037ULL;
  const auto add = [&](double value) {
    std::uint64_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned int byte = 0; byte < 8U; ++byte) {
      hash ^= (bits >> (8U * byte)) & 255U;
      hash *= 1099511628211ULL;
    }
  };
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    add(geometry.locations[i].x);
    add(geometry.locations[i].y);
    add(geometry.steering[i].minimum_rad);
    add(geometry.steering[i].maximum_rad);
    add(geometry.steering[i].margin_rad);
    add(geometry.steering[i].measurement_tolerance_rad);
  }
  for (const auto & m : limits.modules) {
    add(m.steering_speed);
    add(m.steering_acceleration);
    add(m.steering_jerk);
    add(m.wheel_speed);
    add(m.wheel_acceleration);
    add(m.steering_braking_acceleration);
    add(m.steering_braking_jerk);
  }
  add(limits.linear_speed);
  add(limits.angular_speed);
  add(limits.linear_acceleration);
  add(limits.angular_acceleration);
  add(limits.equivalent_jerk);
  add(limits.linear_deceleration);
  add(limits.braking_jerk);
  add(limits.centripetal_acceleration);
  return hash;
}

ChassisTrajectoryAdmission::ChassisTrajectoryAdmission(
  ChassisTrajectoryExecutor & executor, const ChassisAdmissionConfig & config) noexcept
: executor_(executor),
  config_(config),
  limits_version_(chassis_limits_version(config.geometry, config.limits))
{
  valid_config_ =
    coordinated::valid_limits(config.limits) && config.handoff_lead_ns >= 0 &&
    config.max_state_age_ns > 0 && config.clock_jump_tolerance_ns > 0 &&
    std::isfinite(config.handoff_margin_s) && config.handoff_margin_s >= 0.0 &&
    std::any_of(config.session.begin(), config.session.end(), [](auto byte) { return byte != 0U; });
}

AdmissionResult ChassisTrajectoryAdmission::consume(
  const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence,
  std::uint64_t command_epoch, bool combined) noexcept
{
  if (session != config_.session) {
    return result(AdmissionReason::session);
  }
  ChassisTrajectoryProgress progress{};
  if (!executor_.read_progress(progress)) {
    return result(AdmissionReason::not_ready);
  }
  if (epoch != progress.epoch) {
    return result(AdmissionReason::epoch);
  }
  if (epoch_ != epoch) {
    epoch_ = epoch;
    high_water_ = 0U;
    saved_ = {};
    has_anchor_ = false;
    awaiting_install_ = false;
    // generation stays monotonic across epochs within this activation.
  }
  auto & cursor = cursors_[combined ? 1U : 0U];
  const auto round = command_epoch ? command_epoch : epoch;
  if (round < cursor.epoch) {
    return result(AdmissionReason::epoch);
  }
  if (round != cursor.epoch) {
    cursor = {round, 0U};
  }
  high_water_ = cursor.sequence;
  if (sequence == 0U || sequence <= cursor.sequence) {
    return result(AdmissionReason::sequence);
  }
  high_water_ = cursor.sequence = sequence;
  return result(AdmissionReason::accepted);
}

bool ChassisTrajectoryAdmission::reconcile_install(
  const ChassisTrajectoryStateView & state) noexcept
{
  if (state.progress.epoch != epoch_) {
    return false;
  }
  if (awaiting_install_ && state.observed_generation >= proposed_.generation) {
    if (state.progress.timeline_revision == proposed_.sequence) {
      saved_ = proposed_.timeline;
      anchor_ros_ns_ = proposed_.clock_anchor_ros_ns;
      anchor_steady_ns_ = proposed_.clock_anchor_steady_ns;
      has_anchor_ = true;
    }
    awaiting_install_ = false;
  }
  const auto revision = saved_.path.count ? saved_.owners[saved_.path.count - 1].sequence : 0U;
  return revision == state.progress.timeline_revision;
}

AdmissionResult ChassisTrajectoryAdmission::check_bounds(
  const ChassisTrajectoryRequest & request) const noexcept
{
  for (std::size_t i = 0; i < request.trajectory.count; ++i) {
    const auto & b = request.bounds[i];
    const auto status = coordinated::check_reference_bounds(config_.geometry, b, config_.limits);
    if (status == coordinated::BuildStatus::ready) {
      continue;
    }
    AdmissionResult rejection{AdmissionReason::limit, static_cast<std::uint8_t>(i)};
    if (status == coordinated::BuildStatus::invalid_input) {
      rejection.reason = AdmissionReason::geometry;
      return rejection;
    }
    if (status == coordinated::BuildStatus::outside_stop_domain) {
      rejection.reason = AdmissionReason::stop_reserve;
      rejection.quantity = AdmissionQuantity::stop_reserve;
      return rejection;
    }
    const auto exceeds = [&](double value, double limit, AdmissionQuantity quantity) {
      if (value <= limit) {
        return false;
      }
      rejection.quantity = quantity;
      rejection.value = value;
      rejection.limit = limit;
      return true;
    };
    for (std::size_t m = 0; m < kSwerveModuleCount; ++m) {
      const auto & bounds = b.modules[m];
      const auto & cap = config_.limits.modules[m];
      const auto & angle = config_.geometry.steering[m];
      if (bounds.minimum_angle < angle.minimum_rad + angle.margin_rad) {
        rejection.quantity = AdmissionQuantity::steering_angle;
        rejection.value = bounds.minimum_angle;
        rejection.limit = angle.minimum_rad + angle.margin_rad;
        return rejection;
      }
      if (
        exceeds(
          bounds.maximum_angle, angle.maximum_rad - angle.margin_rad,
          AdmissionQuantity::steering_angle) ||
        exceeds(
          bounds.steering_derivatives[0], cap.steering_speed, AdmissionQuantity::steering_rate) ||
        exceeds(
          bounds.steering_derivatives[1], cap.steering_acceleration,
          AdmissionQuantity::steering_acceleration) ||
        exceeds(
          bounds.steering_derivatives[2], cap.steering_jerk, AdmissionQuantity::steering_jerk) ||
        exceeds(bounds.wheel_derivatives[0], cap.wheel_speed, AdmissionQuantity::wheel_speed) ||
        exceeds(
          bounds.wheel_derivatives[1], cap.wheel_acceleration,
          AdmissionQuantity::wheel_acceleration)) {
        return rejection;
      }
    }
    const auto & l = config_.limits;
    if (
      exceeds(b.planar[0], l.linear_speed, AdmissionQuantity::linear_speed) ||
      exceeds(b.planar[1], l.linear_acceleration, AdmissionQuantity::linear_acceleration) ||
      exceeds(b.angular[0], l.angular_speed, AdmissionQuantity::angular_speed) ||
      exceeds(b.angular[1], l.angular_acceleration, AdmissionQuantity::angular_acceleration) ||
      exceeds(b.equivalent[2], l.equivalent_jerk, AdmissionQuantity::equivalent_jerk) ||
      exceeds(b.centripetal, l.centripetal_acceleration, AdmissionQuantity::centripetal)) {
      return rejection;
    }
    rejection.reason = AdmissionReason::geometry;
    return rejection;
  }
  return result(AdmissionReason::accepted);
}

AdmissionResult ChassisTrajectoryAdmission::continuity(
  const ChassisTrajectoryRequest & request, const ChassisTrajectoryStateView & state) const noexcept
{
  coordinated::Sample old{}, next{};
  if (!coordinated::sample_trajectory(candidate_, coordinated::Phase{0.0}, next)) {
    return result(AdmissionReason::geometry);
  }
  const bool tracking =
    saved_.path.count && request.replace_from_ros_ns > saved_.owners[0].start_ns;
  if (tracking) {
    const double phase = saved_.phase(request.replace_from_ros_ns);
    if (phase + config_.handoff_margin_s >= saved_.path.track_end_s) {
      return result(AdmissionReason::late_handoff);
    }
    if (!coordinated::predecessor(saved_, request.replace_from_ros_ns, old)) {
      return result(AdmissionReason::not_ready);
    }
  } else {
    old.steering_angle = state.reference.steering_angle;
  }
  AdmissionResult rejection = result(AdmissionReason::accepted);
  double largest_ratio = 1.0;
  const auto compare = [&](double a, double b, double tolerance, AdmissionQuantity quantity) {
    const double difference = std::abs(a - b);
    // Compare normalized violations so different physical units are never ranked directly.
    if (difference / tolerance > largest_ratio) {
      largest_ratio = difference / tolerance;
      rejection = {AdmissionReason::continuity, 0U, quantity, difference, tolerance};
    }
  };
  for (std::size_t i = 0; i < 4U; ++i) {
    compare(old.steering_angle[i], next.steering_angle[i], 1e-6, AdmissionQuantity::steering_angle);
    compare(old.steering_rate[i], next.steering_rate[i], 1e-6, AdmissionQuantity::steering_rate);
    compare(
      old.steering_acceleration[i], next.steering_acceleration[i], 1e-5,
      AdmissionQuantity::steering_acceleration);
    compare(old.wheel_speed[i], next.wheel_speed[i], 1e-6, AdmissionQuantity::wheel_speed);
  }
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    compare(
      old.velocity[axis], next.velocity[axis], 1e-6,
      axis == 2U ? AdmissionQuantity::angular_speed : AdmissionQuantity::linear_speed);
    if (tracking) {
      compare(
        old.acceleration[axis], next.acceleration[axis], 1e-5,
        axis == 2U ? AdmissionQuantity::angular_acceleration
                   : AdmissionQuantity::linear_acceleration);
    }
  }
  return rejection;
}

AdmissionResult ChassisTrajectoryAdmission::commit(
  const ChassisTrajectoryRequest & request, const ChassisTrajectoryProgress & expected,
  bool publish) noexcept
{
  ChassisTrajectoryProgress current{};
  if (
    !executor_.read_progress(current) || !same_progress(current, expected) ||
    generation_ == std::numeric_limits<std::uint64_t>::max()) {
    return result(AdmissionReason::not_ready);
  }
  auto & image = proposed_;
  const auto status = coordinated::splice(
    saved_, now_ns_, {request.replace_from_ros_ns, request.sequence}, candidate_, image.timeline);
  if (status == coordinated::SpliceStatus::capacity) {
    return result(AdmissionReason::capacity);
  }
  if (status != coordinated::SpliceStatus::ready) {
    return result(AdmissionReason::geometry);
  }
  if (!executor_.read_progress(current) || !same_progress(current, expected)) {
    return result(AdmissionReason::not_ready);
  }
  image.epoch = epoch_;
  image.generation = ++generation_;
  image.base_revision = request.base_revision;
  image.sequence = request.sequence;
  image.replace_from_ns = request.replace_from_ros_ns;
  image.clock_anchor_ros_ns = candidate_anchor_ros_ns_;
  image.clock_anchor_steady_ns = candidate_anchor_steady_ns_;
  awaiting_install_ = true;
  if (publish) {
    executor_.writing_image() = image;
    executor_.publish_image();
  }
  return result(AdmissionReason::accepted);
}

AdmissionResult ChassisTrajectoryAdmission::replace(
  const ChassisTrajectoryRequest & request, const ChassisAdmissionContext & context,
  const ChassisTrajectoryStateView & state, bool publish) noexcept
{
  auto checked = consume(
    request.session, request.epoch, request.sequence, context.command_epoch, context.combined);
  if (checked.reason != AdmissionReason::accepted) {
    return checked;
  }
  if (!valid_config_ || !reconcile_install(state)) {
    return result(AdmissionReason::not_ready);
  }
  if (!context.clock_synchronized) {
    return result(AdmissionReason::clock_unconfirmed);
  }
  if (context.ros_now_ns < 0 || context.steady_now_ns < 0 || request.replace_from_ros_ns < 0) {
    return result(AdmissionReason::clock_jump);
  }
  const std::int64_t ros_lead = request.replace_from_ros_ns - context.ros_now_ns;
  if (ros_lead < config_.handoff_lead_ns || ros_lead > kMaximumHandoffNs) {
    return result(
      ros_lead < config_.handoff_lead_ns ? AdmissionReason::late_lead : AdmissionReason::horizon);
  }
  if (!has_anchor_) {
    candidate_anchor_ros_ns_ = context.ros_now_ns;
    candidate_anchor_steady_ns_ = context.steady_now_ns;
  } else {
    candidate_anchor_ros_ns_ = anchor_ros_ns_;
    candidate_anchor_steady_ns_ = anchor_steady_ns_;
  }
  std::int64_t plan_now_ns = 0;
  if (!plan_time_from_steady(
        candidate_anchor_ros_ns_, candidate_anchor_steady_ns_, context.steady_now_ns,
        plan_now_ns)) {
    return result(AdmissionReason::clock_jump);
  }
  std::int64_t mapped_lead = 0;
  if (!subtract_ns(request.replace_from_ros_ns, plan_now_ns, mapped_lead)) {
    return result(AdmissionReason::clock_jump);
  }
  if (!close_enough(ros_lead, mapped_lead, config_.clock_jump_tolerance_ns)) {
    return result(AdmissionReason::clock_jump);
  }
  if (mapped_lead < config_.handoff_lead_ns) {
    return result(AdmissionReason::late_lead);
  }
  if (mapped_lead > kMaximumHandoffNs) {
    return result(AdmissionReason::horizon);
  }
  now_ns_ = plan_now_ns;
  if (request.limits_version != limits_version_) {
    return result(AdmissionReason::limits_version);
  }
  if (
    request.trajectory.count == 0U ||
    request.trajectory.count > coordinated::kMaximumTrajectorySegments) {
    return result(AdmissionReason::geometry);
  }
  if (
    state.published_at_steady_ns < 0 || context.steady_now_ns < state.published_at_steady_ns ||
    context.steady_now_ns - state.published_at_steady_ns > config_.max_state_age_ns ||
    (state.progress.state != ChassisTrajectoryState::track &&
     state.progress.state != ChassisTrajectoryState::holding)) {
    return result(AdmissionReason::not_ready);
  }
  if (awaiting_install_) {
    return result(AdmissionReason::busy);
  }
  if (request.base_revision != state.progress.timeline_revision) {
    return result(AdmissionReason::base_changed);
  }
  if (state.progress.state == ChassisTrajectoryState::holding && !context.measured_stopped) {
    return result(AdmissionReason::not_stopped);
  }
  const auto built = coordinated::admit_trajectory_with_bounds(
    config_.geometry, request.trajectory, request.bounds, config_.limits, candidate_);
  if (built != coordinated::BuildStatus::ready) {
    // Reconstruct field-level diagnostics only for a rejected request.
    checked = check_bounds(request);
    if (checked.reason != AdmissionReason::accepted) {
      return checked;
    }
    if (built == coordinated::BuildStatus::outside_stop_domain) {
      return result(AdmissionReason::stop_reserve);
    }
    if (built == coordinated::BuildStatus::needs_reorientation) {
      // A mismatched declared segment-start derivative can be rejected before
      // a candidate exists. Report its physical seam deviation when available.
      coordinated::Sample expected{};
      expected.steering_angle = state.reference.steering_angle;
      if (saved_.path.count && request.replace_from_ros_ns > saved_.owners[0].start_ns) {
        if (!coordinated::predecessor(saved_, request.replace_from_ros_ns, expected)) {
          return result(AdmissionReason::continuity);
        }
      }
      auto rejection = result(AdmissionReason::continuity);
      double ratio = 1.0;
      const auto & initial = request.trajectory.segments[0];
      const auto compare =
        [&](double actual, double reference, double tolerance, AdmissionQuantity quantity) {
          const double deviation = std::abs(actual - reference);
          if (deviation / tolerance > ratio) {
            ratio = deviation / tolerance;
            rejection = {AdmissionReason::continuity, 0U, quantity, deviation, tolerance};
          }
        };
      for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
        compare(
          initial.steering_angle[i], expected.steering_angle[i], 1e-6,
          AdmissionQuantity::steering_angle);
        compare(
          initial.steering_rate[i], expected.steering_rate[i], 1e-6,
          AdmissionQuantity::steering_rate);
        compare(
          initial.steering_acceleration[i], expected.steering_acceleration[i], 1e-5,
          AdmissionQuantity::steering_acceleration);
      }
      return rejection;
    }
    return result(AdmissionReason::geometry);
  }
  checked = continuity(request, state);
  if (checked.reason != AdmissionReason::accepted) {
    return checked;
  }
  const double preview = std::min(candidate_.track_end_s, config_.handoff_margin_s);
  if (
    !coordinated::begin_path_stop(candidate_, 0., config_.limits) ||
    !coordinated::begin_path_stop(candidate_, preview, config_.limits)) {
    return result(AdmissionReason::stop_reserve);
  }
  return commit(request, state.progress, publish);
}

AdmissionResult ChassisTrajectoryAdmission::stop(
  const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence) noexcept
{
  const auto checked = consume(session, epoch, sequence);
  if (checked.reason != AdmissionReason::accepted) {
    return checked;
  }
  executor_.request_stop(epoch);
  return result(AdmissionReason::stop_accepted);
}
}  // namespace ctrl_swerve
