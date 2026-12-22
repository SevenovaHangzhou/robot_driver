#include "ctrl_swerve/coordinated_reference.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
bool positive(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

template <std::size_t N>
bool valid_absolute_bounds(const std::array<double, N> & values) noexcept
{
  for (double value : values) {
    if (!std::isfinite(value) || value < 0.0) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool track_admitted(const ReferenceBounds & bounds, const Limits & limits) noexcept
{
  if (
    !valid_limits(limits) || !valid_absolute_bounds(bounds.planar) ||
    !valid_absolute_bounds(bounds.angular) || !valid_absolute_bounds(bounds.equivalent) ||
    !std::isfinite(bounds.centripetal) || bounds.centripetal < 0.0 ||
    bounds.planar[0] > limits.linear_speed || bounds.angular[0] > limits.angular_speed ||
    bounds.planar[1] > limits.linear_acceleration ||
    bounds.angular[1] > limits.angular_acceleration ||
    bounds.equivalent[2] > limits.equivalent_jerk ||
    bounds.centripetal > limits.centripetal_acceleration) {
    return false;
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & module = bounds.modules[i];
    const auto & limit = limits.modules[i];
    if (
      !std::isfinite(module.minimum_angle) || !std::isfinite(module.maximum_angle) ||
      module.minimum_angle > module.maximum_angle ||
      !valid_absolute_bounds(module.steering_derivatives) ||
      !valid_absolute_bounds(module.wheel_derivatives) ||
      module.steering_derivatives[0] > limit.steering_speed ||
      module.steering_derivatives[1] > limit.steering_acceleration ||
      module.steering_derivatives[2] > limit.steering_jerk ||
      module.wheel_derivatives[0] > limit.wheel_speed ||
      module.wheel_derivatives[1] > limit.wheel_acceleration) {
      return false;
    }
  }
  return true;
}

namespace
{

// Intersect a*y^2 + b*y <= c with the admitted positive reciprocal duration.
// Scaling and the rationalized positive root avoid squared coefficients and cancellation.
bool constrain_rate(long double a, long double b, long double c, long double & upper) noexcept
{
  if (c < 0.0L) {
    return false;
  }
  if (a == 0.0L && b == 0.0L) {
    return true;
  }
  if (c == 0.0L) {
    return false;
  }
  long double root;
  if (a == 0.0L) {
    root = c / b;
  } else {
    const long double scale = std::max(a, std::max(b, c));
    a /= scale;
    b /= scale;
    c /= scale;
    root = (2.0L * c) / (b + std::hypot(b, 2.0L * std::sqrt(a) * std::sqrt(c)));
  }
  if (!(root > 0.0L)) {
    return false;
  }
  upper = std::min(upper, root);
  return true;
}

template <std::size_t N>
bool all_zero(const std::array<double, N> & values) noexcept
{
  for (double value : values) {
    if (value != 0.0) {
      return false;
    }
  }
  return true;
}

bool stationary(const ReferenceJet & jet) noexcept
{
  if (!all_zero(jet.velocity) || !all_zero(jet.velocity_d1)) {
    return false;
  }
  for (const auto & module : jet.modules) {
    if (
      module.speed != 0.0 || module.speed_d1 != 0.0 || module.angle_d1 != 0.0 ||
      module.angle_d2 != 0.0) {
      return false;
    }
  }
  return true;
}

bool angles_admitted(const ReferenceBounds & bounds, const Geometry & geometry) noexcept
{
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & limit = geometry.steering[i];
    const double lower = limit.minimum_rad + limit.margin_rad;
    const double upper = limit.maximum_rad - limit.margin_rad;
    if (
      !std::isfinite(limit.minimum_rad) || !std::isfinite(limit.maximum_rad) ||
      !std::isfinite(limit.margin_rad) || limit.margin_rad < 0.0 || !std::isfinite(lower) ||
      !std::isfinite(upper) || lower > upper || bounds.modules[i].minimum_angle < lower ||
      bounds.modules[i].maximum_angle > upper) {
      return false;
    }
  }
  return true;
}
}  // namespace

bool valid_limits(const Limits & limits) noexcept
{
  if (
    !positive(limits.linear_speed) || !positive(limits.angular_speed) ||
    !positive(limits.linear_acceleration) || !positive(limits.angular_acceleration) ||
    !positive(limits.equivalent_jerk) || !positive(limits.linear_deceleration) ||
    !positive(limits.braking_jerk) || !positive(limits.centripetal_acceleration)) {
    return false;
  }
  for (const auto & module : limits.modules) {
    if (
      !positive(module.steering_speed) || !positive(module.steering_acceleration) ||
      !positive(module.steering_jerk) || !positive(module.wheel_speed) ||
      !positive(module.wheel_acceleration) || !positive(module.steering_braking_acceleration) ||
      !positive(module.steering_braking_jerk)) {
      return false;
    }
  }
  return true;
}

Limits braking_limits(const Limits & limits) noexcept
{
  Limits braking = limits;
  braking.linear_acceleration = limits.linear_deceleration;
  braking.equivalent_jerk = limits.braking_jerk;
  for (auto & module : braking.modules) {
    module.steering_acceleration = module.steering_braking_acceleration;
    module.steering_jerk = module.steering_braking_jerk;
  }
  return braking;
}

std::optional<double> conservative_stop_duration(
  const ReferenceBounds & bounds, const Limits & track_limits) noexcept
{
  const Limits limits = braking_limits(track_limits);
  if (!track_admitted(bounds, limits)) {
    return std::nullopt;
  }
  bool at_rest = all_zero(bounds.planar) && all_zero(bounds.angular) && all_zero(bounds.equivalent);
  // Also keep the phase jerk representable by the public double-valued Phase.
  long double upper =
    std::sqrt(static_cast<long double>(std::numeric_limits<double>::max())) / 2.0L;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & module = bounds.modules[i];
    const auto & limit = limits.modules[i];
    const auto & m = module.steering_derivatives;
    const auto & b = module.wheel_derivatives;
    at_rest = at_rest && all_zero(m) && all_zero(b);
    if (
      !constrain_rate(
        0.0L, 2.0L * m[0], static_cast<long double>(limit.steering_acceleration) - m[1], upper) ||
      !constrain_rate(
        4.0L * m[0], 6.0L * m[1], static_cast<long double>(limit.steering_jerk) - m[2], upper) ||
      !constrain_rate(
        0.0L, 2.0L * b[0], static_cast<long double>(limit.wheel_acceleration) - b[1], upper)) {
      return std::nullopt;
    }
  }
  if (
    !constrain_rate(
      0.0L, 2.0L * bounds.planar[0],
      static_cast<long double>(limits.linear_acceleration) - bounds.planar[1], upper) ||
    !constrain_rate(
      0.0L, 2.0L * bounds.angular[0],
      static_cast<long double>(limits.angular_acceleration) - bounds.angular[1], upper) ||
    !constrain_rate(
      4.0L * bounds.equivalent[0], 6.0L * bounds.equivalent[1],
      static_cast<long double>(limits.equivalent_jerk) - bounds.equivalent[2], upper)) {
    return std::nullopt;
  }
  if (at_rest) {
    return 0.0;
  }
  const long double duration = 1.0L / upper;
  if (!std::isfinite(duration) || duration > std::numeric_limits<double>::max()) {
    return std::nullopt;
  }
  // Round toward a longer stop, never toward a violation of the sufficient inequalities.
  const double result =
    std::nextafter(static_cast<double>(duration), std::numeric_limits<double>::infinity());
  return positive(result) ? std::optional<double>{result} : std::nullopt;
}

StopResult begin_stop(const Reference & reference, double phase_s, const Limits & limits) noexcept
{
  if (
    !std::isfinite(phase_s) || phase_s < 0.0 || !positive(reference.duration_s) ||
    phase_s > reference.duration_s || !valid_limits(limits)) {
    return {};
  }
  ReferenceJet jet;
  if (!evaluate_reference(reference, phase_s, jet)) {
    return {};
  }
  // Only the remaining domain needs bounding: once on the constant-target hold of a generated
  // reference, that is the exact tail, otherwise the worker-certified full-domain envelope.
  const bool on_tail =
    reference.duration_s > reference.transition_s && phase_s >= reference.transition_s;
  const auto & bounds = on_tail ? reference.tail_envelope : reference.envelope;
  if (
    !track_admitted(bounds, braking_limits(limits)) ||
    !angles_admitted(bounds, reference.geometry)) {
    return {StopStatus::outside_stop_domain, std::nullopt};
  }
  // Rest requires zero velocity/acceleration, not zero jerk: no snap constraint is imposed.
  if (stationary(jet)) {
    return {StopStatus::already_stopped, PhaseStop{phase_s, 0.0}};
  }
  // The chosen envelope bounds every remaining subinterval.
  const auto duration = conservative_stop_duration(bounds, limits);
  if (
    !duration || *duration == 0.0 ||
    static_cast<long double>(*duration) / 2.0L >
      static_cast<long double>(reference.duration_s) - phase_s) {
    return {StopStatus::outside_stop_domain, std::nullopt};
  }
  return {StopStatus::ready, PhaseStop{phase_s, *duration}};
}

std::optional<Phase> evaluate_stop(const PhaseStop & stop, double elapsed_s) noexcept
{
  if (
    !std::isfinite(stop.initial_phase_s) || stop.initial_phase_s < 0.0 ||
    !std::isfinite(stop.duration_s) || stop.duration_s < 0.0 || !std::isfinite(elapsed_s) ||
    elapsed_s < 0.0) {
    return std::nullopt;
  }
  const long double initial = stop.initial_phase_s;
  const long double duration = stop.duration_s;
  const long double final_position = initial + duration / 2.0L;
  if (final_position > std::numeric_limits<double>::max()) {
    return std::nullopt;
  }
  if (elapsed_s >= stop.duration_s) {
    return Phase{static_cast<double>(final_position), 0.0, 0.0, 0.0};
  }
  const long double inverse = 1.0L / duration;
  const long double jerk = 4.0L * inverse * inverse;
  const long double fraction = static_cast<long double>(elapsed_s) * inverse;
  long double position;
  long double rate;
  long double acceleration;
  if (fraction < 0.5L) {
    position =
      initial + static_cast<long double>(elapsed_s) * (1.0L - (2.0L / 3.0L) * fraction * fraction);
    rate = 1.0L - 2.0L * fraction * fraction;
    acceleration = -4.0L * fraction * inverse;
  } else {
    // Integrating backward from rest avoids cancellation in the terminal derivatives.
    const long double remaining = (duration - elapsed_s) * inverse;
    position = final_position - (2.0L / 3.0L) * (duration - elapsed_s) * remaining * remaining;
    rate = 2.0L * remaining * remaining;
    acceleration = -4.0L * remaining * inverse;
  }
  if (
    !std::isfinite(jerk) || jerk > std::numeric_limits<double>::max() ||
    !std::isfinite(acceleration) || -acceleration > std::numeric_limits<double>::max() ||
    !std::isfinite(position) || !std::isfinite(rate)) {
    return std::nullopt;
  }
  return Phase{
    static_cast<double>(position), static_cast<double>(rate), static_cast<double>(acceleration),
    static_cast<double>(fraction < 0.5L ? -jerk : jerk)};
}

bool sample_stop(
  const Reference & reference, const PhaseStop & stop, double elapsed_s, Sample & output) noexcept
{
  const auto phase = evaluate_stop(stop, elapsed_s);
  return phase && sample_reference(reference, *phase, output);
}
}  // namespace ctrl_swerve::coordinated
