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
{return {reason, 255U, AdmissionQuantity::none, 0.0, 0.0};}
bool same_progress(const ChassisTrajectoryProgress & a, const ChassisTrajectoryProgress & b)
{
  return a.epoch == b.epoch && a.state == b.state &&
         a.active_sequence == b.active_sequence && a.has_pending == b.has_pending;
}
}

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
    add(geometry.locations[i].x); add(geometry.locations[i].y);
    add(geometry.steering[i].minimum_rad); add(geometry.steering[i].maximum_rad);
    add(geometry.steering[i].margin_rad); add(geometry.steering[i].measurement_tolerance_rad);
  }
  for (const auto & m : limits.modules) {
    add(m.steering_speed); add(m.steering_acceleration); add(m.steering_jerk);
    add(m.wheel_speed); add(m.wheel_acceleration);
    add(m.steering_braking_acceleration); add(m.steering_braking_jerk);
  }
  add(limits.linear_speed); add(limits.angular_speed); add(limits.linear_acceleration);
  add(limits.angular_acceleration); add(limits.equivalent_jerk);
  add(limits.linear_deceleration); add(limits.braking_jerk); add(limits.centripetal_acceleration);
  return hash;
}

ChassisTrajectoryAdmission::ChassisTrajectoryAdmission(
  ChassisTrajectoryExecutor & executor, const ChassisAdmissionConfig & config) noexcept
: executor_(executor), config_(config),
  limits_version_(chassis_limits_version(config.geometry, config.limits))
{
  valid_config_ = coordinated::valid_limits(config.limits) && config.handoff_lead_ns >= 0 &&
    config.max_state_age_ns > 0 && std::isfinite(config.handoff_margin_s) &&
    config.handoff_margin_s >= 0.0 &&
    std::any_of(config.session.begin(), config.session.end(), [](auto byte) {return byte != 0U;});
}

AdmissionResult ChassisTrajectoryAdmission::consume(
  const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence) noexcept
{
  if (session != config_.session) {return result(AdmissionReason::session);}
  ChassisTrajectoryProgress progress{};
  if (!executor_.read_progress(progress)) {return result(AdmissionReason::not_ready);}
  if (epoch != progress.epoch) {return result(AdmissionReason::epoch);}
  if (epoch_ != epoch) {
    epoch_ = epoch;
    high_water_ = 0U;
    saved_ = {};
    // generation stays monotonic across epochs within this activation.
  }
  if (sequence == 0U || sequence <= high_water_) {return result(AdmissionReason::sequence);}
  high_water_ = sequence;
  return result(AdmissionReason::accepted);
}

bool ChassisTrajectoryAdmission::refresh() noexcept
{
  if (const auto * state = executor_.acquire_state()) {state_ = *state; have_state_ = true;}
  if (!have_state_ || state_.progress.epoch != epoch_) {return false;}
  if (saved_.has_pending && state_.progress.active_sequence == saved_.pending_sequence) {
    saved_.active = saved_.pending;
    saved_.active_sequence = saved_.pending_sequence;
    saved_.active_start_ros_ns = saved_.pending_start_ros_ns;
    saved_.has_active = true;
    saved_.has_pending = false;
  } else if (saved_.has_pending && state_.observed_generation >= saved_.generation &&
    !state_.progress.has_pending)
  {
    saved_.has_pending = false;
  }
  if (state_.progress.active_sequence == 0U) {saved_.has_active = false; saved_.active_sequence = 0U;}
  return !saved_.has_active || saved_.active_sequence == state_.progress.active_sequence;
}

AdmissionResult ChassisTrajectoryAdmission::check_bounds(
  const ChassisTrajectoryRequest & request) const noexcept
{
  for (std::size_t i = 0; i < request.trajectory.count; ++i) {
    const auto & b = request.bounds[i];
    const auto status = coordinated::check_reference_bounds(config_.geometry, b, config_.limits);
    if (status == coordinated::BuildStatus::ready) {continue;}
    AdmissionResult rejection{AdmissionReason::limit, static_cast<std::uint8_t>(i)};
    if (status == coordinated::BuildStatus::invalid_input) {
      rejection.reason = AdmissionReason::geometry; return rejection;
    }
    if (status == coordinated::BuildStatus::outside_stop_domain) {
      rejection.reason = AdmissionReason::stop_reserve;
      rejection.quantity = AdmissionQuantity::stop_reserve; return rejection;
    }
    const auto exceeds = [&](double value, double limit, AdmissionQuantity quantity) {
      if (value <= limit) {return false;}
      rejection.quantity = quantity; rejection.value = value; rejection.limit = limit; return true;
    };
    for (std::size_t m = 0; m < kSwerveModuleCount; ++m) {
      const auto & bounds = b.modules[m];
      const auto & cap = config_.limits.modules[m];
      const auto & angle = config_.geometry.steering[m];
      if (bounds.minimum_angle < angle.minimum_rad + angle.margin_rad) {
        rejection.quantity = AdmissionQuantity::steering_angle;
        rejection.value = bounds.minimum_angle;
        rejection.limit = angle.minimum_rad + angle.margin_rad; return rejection;
      }
      if (exceeds(bounds.maximum_angle, angle.maximum_rad - angle.margin_rad,
          AdmissionQuantity::steering_angle) ||
        exceeds(bounds.steering_derivatives[0], cap.steering_speed, AdmissionQuantity::steering_rate) ||
        exceeds(bounds.steering_derivatives[1], cap.steering_acceleration,
          AdmissionQuantity::steering_acceleration) ||
        exceeds(bounds.steering_derivatives[2], cap.steering_jerk, AdmissionQuantity::steering_jerk) ||
        exceeds(bounds.wheel_derivatives[0], cap.wheel_speed, AdmissionQuantity::wheel_speed) ||
        exceeds(bounds.wheel_derivatives[1], cap.wheel_acceleration, AdmissionQuantity::wheel_acceleration))
      {return rejection;}
    }
    const auto & l = config_.limits;
    if (exceeds(b.planar[0], l.linear_speed, AdmissionQuantity::linear_speed) ||
      exceeds(b.planar[1], l.linear_acceleration, AdmissionQuantity::linear_acceleration) ||
      exceeds(b.angular[0], l.angular_speed, AdmissionQuantity::angular_speed) ||
      exceeds(b.angular[1], l.angular_acceleration, AdmissionQuantity::angular_acceleration) ||
      exceeds(b.equivalent[2], l.equivalent_jerk, AdmissionQuantity::equivalent_jerk) ||
      exceeds(b.centripetal, l.centripetal_acceleration, AdmissionQuantity::centripetal))
    {return rejection;}
    rejection.reason = AdmissionReason::geometry;
    return rejection;
  }
  return result(AdmissionReason::accepted);
}

AdmissionResult ChassisTrajectoryAdmission::continuity(
  const ChassisTrajectoryRequest & request) const noexcept
{
  coordinated::Sample old{}, next{};
  if (!coordinated::sample_trajectory(candidate_, coordinated::Phase{0.0}, next)) {
    return result(AdmissionReason::geometry);
  }
  const bool tracking = state_.progress.state == ChassisTrajectoryState::track;
  if (tracking) {
    if (!saved_.has_active || request.replace_from_ros_ns < saved_.active_start_ros_ns) {
      return result(AdmissionReason::not_ready);
    }
    const double phase = static_cast<double>(request.replace_from_ros_ns -
      saved_.active_start_ros_ns) * 1e-9;
    if (phase + config_.handoff_margin_s >= saved_.active.track_end_s) {
      return result(AdmissionReason::late_handoff);
    }
    if (!coordinated::sample_trajectory(saved_.active, coordinated::Phase{phase}, old)) {
      return result(AdmissionReason::not_ready);
    }
  } else {old.steering_angle = state_.reference.steering_angle;}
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
    compare(old.steering_acceleration[i], next.steering_acceleration[i], 1e-5,
      AdmissionQuantity::steering_acceleration);
    compare(old.wheel_speed[i], next.wheel_speed[i], 1e-6, AdmissionQuantity::wheel_speed);
  }
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    compare(old.velocity[axis], next.velocity[axis], 1e-6,
      axis == 2U ? AdmissionQuantity::angular_speed : AdmissionQuantity::linear_speed);
    if (tracking) {
      compare(old.acceleration[axis], next.acceleration[axis], 1e-5,
        axis == 2U ? AdmissionQuantity::angular_acceleration : AdmissionQuantity::linear_acceleration);
    }
  }
  return rejection;
}

AdmissionResult ChassisTrajectoryAdmission::commit(const ChassisTrajectoryRequest & request) noexcept
{
  ChassisTrajectoryProgress current{};
  if (!executor_.read_progress(current) || !same_progress(current, state_.progress) ||
    generation_ == std::numeric_limits<std::uint64_t>::max())
  {return result(AdmissionReason::not_ready);}
  auto & image = executor_.writing_image();
  image.epoch = epoch_; image.generation = ++generation_;
  image.has_active = saved_.has_active;
  image.active_sequence = saved_.active_sequence;
  image.active_start_ros_ns = saved_.has_active ? saved_.active_start_ros_ns : 0;
  if (saved_.has_active) {image.active = saved_.active;}
  image.has_pending = true; image.pending_sequence = request.sequence;
  image.pending_start_ros_ns = request.replace_from_ros_ns; image.pending = candidate_;
  // Serialized producer remembers its publication immediately; a second callback is
  // BUSY even before RT first observes it. This is not a transport-slot hold protocol.
  saved_ = image;
  executor_.publish_image();
  return result(AdmissionReason::accepted);
}

AdmissionResult ChassisTrajectoryAdmission::replace(
  const ChassisTrajectoryRequest & request, const ChassisAdmissionContext & context) noexcept
{
  auto checked = consume(request.session, request.epoch, request.sequence);
  if (checked.reason != AdmissionReason::accepted) {return checked;}
  if (!valid_config_) {return result(AdmissionReason::not_ready);}
  if (!context.clock_synchronized) {return result(AdmissionReason::clock_unconfirmed);}
  if (context.ros_now_ns < 0 || request.replace_from_ros_ns < context.ros_now_ns ||
    request.replace_from_ros_ns - context.ros_now_ns < config_.handoff_lead_ns)
  {return result(AdmissionReason::late_lead);}
  if (request.limits_version != limits_version_) {return result(AdmissionReason::limits_version);}
  if (request.trajectory.count == 0U || request.trajectory.count > coordinated::kMaximumTrajectorySegments)
  {return result(AdmissionReason::geometry);}
  if (!refresh() || context.steady_now_ns < state_.published_at_steady_ns ||
    context.steady_now_ns - state_.published_at_steady_ns > config_.max_state_age_ns ||
    (state_.progress.state != ChassisTrajectoryState::track &&
    state_.progress.state != ChassisTrajectoryState::holding))
  {return result(AdmissionReason::not_ready);}
  if (saved_.has_pending || state_.progress.has_pending) {return result(AdmissionReason::busy);}
  if (request.base_active_sequence != state_.progress.active_sequence) {
    return result(AdmissionReason::base_changed);
  }
  if (state_.progress.state == ChassisTrajectoryState::holding && !context.measured_stopped) {
    return result(AdmissionReason::not_stopped);
  }
  const auto built = coordinated::admit_trajectory_with_bounds(config_.geometry, request.trajectory,
    request.bounds, config_.limits, candidate_);
  if (built != coordinated::BuildStatus::ready) {
    // Reconstruct field-level diagnostics only for a rejected request.
    checked = check_bounds(request);
    if (checked.reason != AdmissionReason::accepted) {return checked;}
    if (built == coordinated::BuildStatus::outside_stop_domain) {return result(AdmissionReason::stop_reserve);}
    if (built == coordinated::BuildStatus::needs_reorientation) {
      // A mismatched declared segment-start derivative can be rejected before
      // a candidate exists. Report its physical seam deviation when available.
      coordinated::Sample expected{};
      expected.steering_angle = state_.reference.steering_angle;
      if (saved_.has_active && request.replace_from_ros_ns >= saved_.active_start_ros_ns) {
        const double phase = static_cast<double>(request.replace_from_ros_ns -
          saved_.active_start_ros_ns) * 1e-9;
        if (!coordinated::sample_trajectory(saved_.active, coordinated::Phase{phase}, expected)) {
          return result(AdmissionReason::continuity);
        }
      }
      auto rejection = result(AdmissionReason::continuity);
      double ratio = 1.0;
      const auto & initial = request.trajectory.segments[0];
      const auto compare = [&](double actual, double reference, double tolerance,
        AdmissionQuantity quantity) {
        const double deviation = std::abs(actual - reference);
        if (deviation / tolerance > ratio) {
          ratio = deviation / tolerance;
          rejection = {AdmissionReason::continuity, 0U, quantity, deviation, tolerance};
        }
      };
      for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
        compare(initial.steering_angle[i], expected.steering_angle[i], 1e-6,
          AdmissionQuantity::steering_angle);
        compare(initial.steering_rate[i], expected.steering_rate[i], 1e-6,
          AdmissionQuantity::steering_rate);
        compare(initial.steering_acceleration[i], expected.steering_acceleration[i], 1e-5,
          AdmissionQuantity::steering_acceleration);
      }
      return rejection;
    }
    return result(AdmissionReason::geometry);
  }
  checked = continuity(request);
  if (checked.reason != AdmissionReason::accepted) {return checked;}
  const double preview = std::min(candidate_.track_end_s, config_.handoff_margin_s);
  if (!coordinated::begin_path_stop(candidate_, 0., config_.limits) ||
    !coordinated::begin_path_stop(candidate_, preview, config_.limits))
  {return result(AdmissionReason::stop_reserve);}
  return commit(request);
}

AdmissionResult ChassisTrajectoryAdmission::stop(
  const ChassisSession & session, std::uint64_t epoch, std::uint64_t sequence) noexcept
{
  const auto checked = consume(session, epoch, sequence);
  if (checked.reason != AdmissionReason::accepted) {return checked;}
  executor_.request_stop(epoch);
  return result(AdmissionReason::stop_accepted);
}
}  // namespace ctrl_swerve
