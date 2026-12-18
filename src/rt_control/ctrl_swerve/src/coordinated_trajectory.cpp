#include "ctrl_swerve/coordinated_trajectory.hpp"
#include "ctrl_swerve/path_stop.hpp"

#include <algorithm>
#include <cmath>

namespace ctrl_swerve::coordinated
{
namespace
{
// ELECTRI-295 (2026-12-18): absolute SI tolerances for adjacent segments in one
// request. A replacement across requests has its own stricter handoff contract.
constexpr double kSeamAngleOrSpeed = 1e-4;
constexpr double kSeamAcceleration = 1e-3;

bool same(double a, double b, double tolerance) noexcept
{
  return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance;
}

// Jerk may step. Compare signed wheel speeds as well as the body twist because
// translation and rotation errors can add at an individual module.
bool continuous(const ReferenceJet & left, const ReferenceJet & right) noexcept
{
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    if (!same(left.velocity[axis], right.velocity[axis], kSeamAngleOrSpeed) ||
      !same(left.velocity_d1[axis], right.velocity_d1[axis], kSeamAcceleration))
    {
      return false;
    }
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & a = left.modules[i];
    const auto & b = right.modules[i];
    if (!same(a.angle, b.angle, kSeamAngleOrSpeed) ||
      !same(a.angle_d1, b.angle_d1, kSeamAngleOrSpeed) ||
      !same(a.angle_d2, b.angle_d2, kSeamAcceleration) ||
      !same(a.speed, b.speed, kSeamAngleOrSpeed))
    {
      return false;
    }
  }
  return true;
}

void merge_bounds(ReferenceBounds & total, const ReferenceBounds & part) noexcept
{
  for (std::size_t order = 0; order < 3U; ++order) {
    total.planar[order] = std::max(total.planar[order], part.planar[order]);
    total.angular[order] = std::max(total.angular[order], part.angular[order]);
    total.equivalent[order] = std::max(total.equivalent[order], part.equivalent[order]);
  }
  total.centripetal = std::max(total.centripetal, part.centripetal);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    auto & target = total.modules[i];
    const auto & source = part.modules[i];
    target.minimum_angle = std::min(target.minimum_angle, source.minimum_angle);
    target.maximum_angle = std::max(target.maximum_angle, source.maximum_angle);
    for (std::size_t order = 0; order < 3U; ++order) {
      target.steering_derivatives[order] = std::max(
        target.steering_derivatives[order], source.steering_derivatives[order]);
    }
    for (std::size_t order = 0; order < 2U; ++order) {
      target.wheel_derivatives[order] = std::max(
        target.wheel_derivatives[order], source.wheel_derivatives[order]);
    }
  }
}

// At a seam the following segment owns the phase; the final endpoint belongs to the last.
bool locate_index(const Trajectory & trajectory, double phase_s, std::size_t & index) noexcept
{
  if (trajectory.count == 0U || trajectory.count > kMaximumTrajectorySegments ||
    !std::isfinite(trajectory.duration_s) || trajectory.duration_s <= 0.0 ||
    !std::isfinite(phase_s) || phase_s < 0.0 || phase_s > trajectory.duration_s)
  {
    return false;
  }
  for (std::size_t i = 0; i < trajectory.count; ++i) {
    if (phase_s < trajectory.segment_end_s[i] || i + 1U == trajectory.count) {
      index = i;
      return true;
    }
  }
  return false;
}

const Reference * locate(const Trajectory & trajectory, double phase_s, double & local_s) noexcept
{
  std::size_t index = 0U;
  if (!locate_index(trajectory, phase_s, index)) {return nullptr;}
  const double start = index == 0U ? 0.0 : trajectory.segment_end_s[index - 1U];
  const double end = trajectory.segment_end_s[index];
  const auto & segment = trajectory.segments[index];
  // Cumulative addition/subtraction can round by an ulp at a boundary. The
  // transmitted local duration remains the polynomial's normalization time.
  local_s = phase_s == end ? segment.duration_s : std::min(phase_s - start, segment.duration_s);
  return &segment;
}

bool stationary(const ReferenceJet & jet) noexcept
{
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    if (jet.velocity[axis] != 0.0 || jet.velocity_d1[axis] != 0.0) {return false;}
  }
  for (const auto & module : jet.modules) {
    if (module.speed != 0.0 || module.speed_d1 != 0.0 || module.angle_d1 != 0.0 ||
      module.angle_d2 != 0.0)
    {
      return false;
    }
  }
  return true;
}
}  // namespace

bool assemble_trajectory(
  const Reference * segments, std::size_t count, double track_end_s,
  Trajectory & output) noexcept
{
  if (segments == nullptr || count == 0U || count > kMaximumTrajectorySegments ||
    !std::isfinite(track_end_s) || track_end_s < 0.0)
  {
    return false;
  }
  Trajectory result{};
  result.count = count;
  result.track_end_s = track_end_s;
  for (std::size_t i = 0; i < count; ++i) {
    result.segments[i] = segments[i];
    const double end = result.duration_s + segments[i].duration_s;
    if (!std::isfinite(end) || end <= result.duration_s) {return false;}
    result.duration_s = end;
    result.segment_end_s[i] = end;
  }
  if (track_end_s > result.duration_s) {return false;}
  result.remaining[count - 1U] = segments[count - 1U].envelope;
  for (std::size_t i = count - 1U; i > 0U; --i) {
    result.remaining[i - 1U] = result.remaining[i];
    merge_bounds(result.remaining[i - 1U], segments[i - 1U].envelope);
  }
  result.envelope = result.remaining[0];
  output = result;
  return true;
}

BuildStatus check_reference_bounds(
  const Geometry & geometry, const ReferenceBounds & bounds, const Limits & limits) noexcept
{
  const auto finite = [](const auto & values) {
    return std::all_of(values.begin(), values.end(), [](double value) {
      return std::isfinite(value);
    });
  };
  if (!finite(bounds.planar) || !finite(bounds.angular) || !finite(bounds.equivalent) ||
    !std::isfinite(bounds.centripetal))
  {
    return BuildStatus::invalid_input;
  }
  for (const auto & module : bounds.modules) {
    if (!std::isfinite(module.minimum_angle) || !std::isfinite(module.maximum_angle) ||
      !finite(module.steering_derivatives) || !finite(module.wheel_derivatives))
    {
      return BuildStatus::invalid_input;
    }
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & angle = geometry.steering[i];
    const auto & bound = bounds.modules[i];
    if (bound.minimum_angle < angle.minimum_rad + angle.margin_rad ||
      bound.maximum_angle > angle.maximum_rad - angle.margin_rad)
    {
      return BuildStatus::steering_limit;
    }
  }
  if (!track_admitted(bounds, limits)) {return BuildStatus::dynamic_limit;}
  // TRACK derivatives at the handoff must fit the brake limits. The steering
  // phase law also needs jerk headroom when a module is already turning.
  if (!track_admitted(bounds, braking_limits(limits))) {return BuildStatus::outside_stop_domain;}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & d = bounds.modules[i].steering_derivatives;
    if ((d[0] > 0 || d[1] > 0) && d[2] >= limits.modules[i].steering_braking_jerk) {
      return BuildStatus::outside_stop_domain;
    }
  }
  return BuildStatus::ready;
}

BuildStatus admit_polynomial_reference(
  const Geometry & geometry, const PolynomialSegment & segment,
  const Limits & limits, Reference & output) noexcept
{
  Reference reference{};
  const auto prepared = prepare_polynomial_reference(geometry, segment, limits, reference);
  if (prepared != BuildStatus::ready) {return prepared;}
  if (!bound_reference(reference, 0.0, segment.duration_s, reference.envelope)) {
    return BuildStatus::unresolved_bounds;
  }
  const auto checked = check_reference_bounds(geometry, reference.envelope, limits);
  if (checked != BuildStatus::ready) {return checked;}
  output = reference;
  return BuildStatus::ready;
}

namespace
{
BuildStatus admit_trajectory_impl(
  const Geometry & geometry, const TrajectoryRequest & request,
  const std::array<ReferenceBounds, kMaximumTrajectorySegments> * bounds,
  const Limits & limits, Trajectory & output) noexcept
{
  if (request.count == 0U || request.count > kMaximumTrajectorySegments ||
    !std::isfinite(request.track_end_s) || request.track_end_s < 0.0)
  {
    return BuildStatus::invalid_input;
  }
  std::array<Reference, kMaximumTrajectorySegments> segments{};
  for (std::size_t i = 0; i < request.count; ++i) {
    auto status = bounds ?
      prepare_polynomial_reference(geometry, request.segments[i], limits, segments[i]) :
      admit_polynomial_reference(geometry, request.segments[i], limits, segments[i]);
    if (status != BuildStatus::ready) {return status;}
    if (bounds) {
      segments[i].envelope = (*bounds)[i];
      status = check_reference_bounds(geometry, segments[i].envelope, limits);
      if (status != BuildStatus::ready) {return status;}
    }
    if (i != 0U) {
      ReferenceJet initial{};
      if (!evaluate_reference(segments[i], 0.0, initial)) {return BuildStatus::unresolved_bounds;}
      if (!continuous(segments[i - 1U].terminal, initial)) {
        return BuildStatus::needs_reorientation;
      }
    }
  }
  Trajectory result{};
  if (!assemble_trajectory(segments.data(), request.count, request.track_end_s, result)) {
    return BuildStatus::invalid_input;
  }
  // The last TRACK state must be able to stop on the transmitted geometry.
  // The executor also checks the actual handoff and rolling preview phases.
  // A zero-length TRACK interval with a zero-speed seed is also used to prepare
  // geometry before launch. Executable REPLACE independently checks the initial jet.
  ReferenceJet seed{};
  const bool rest_geometry = result.track_end_s == 0 && evaluate_trajectory(result, 0., seed) &&
    seed.velocity == BodyVector{};
  if (!rest_geometry && !begin_path_stop(result, result.track_end_s, limits)) {
    return BuildStatus::outside_stop_domain;
  }
  output = result;
  return BuildStatus::ready;
}

}  // namespace

BuildStatus admit_trajectory(
  const Geometry & geometry, const TrajectoryRequest & request,
  const Limits & limits, Trajectory & output) noexcept
{
  return admit_trajectory_impl(geometry, request, nullptr, limits, output);
}

BuildStatus admit_trajectory_with_bounds(
  const Geometry & geometry, const TrajectoryRequest & request,
  const std::array<ReferenceBounds, kMaximumTrajectorySegments> & bounds,
  const Limits & limits, Trajectory & output) noexcept
{
  return admit_trajectory_impl(geometry, request, &bounds, limits, output);
}

bool trajectory_segment_index(
  const Trajectory & trajectory, double phase_s, std::size_t & index) noexcept
{
  return locate_index(trajectory, phase_s, index);
}

bool sample_within_bounds(const Sample & sample, const ReferenceBounds & bounds) noexcept
{
  const auto at_most = [](double value, double upper) {
    return std::isfinite(value) && std::isfinite(upper) &&
           value <= upper + 1e-12 + 1e-9 * std::abs(upper);
  };
  for (std::size_t i = 0U; i < kSwerveModuleCount; ++i) {
    const auto & module = bounds.modules[i];
    if (!at_most(-sample.steering_angle[i], -module.minimum_angle) ||
      !at_most(sample.steering_angle[i], module.maximum_angle) ||
      !at_most(std::abs(sample.steering_rate[i]), module.steering_derivatives[0]) ||
      !at_most(std::abs(sample.steering_acceleration[i]), module.steering_derivatives[1]) ||
      !at_most(std::abs(sample.steering_jerk[i]), module.steering_derivatives[2]) ||
      !at_most(std::abs(sample.wheel_speed[i]), module.wheel_derivatives[0]) ||
      !at_most(std::abs(sample.wheel_acceleration[i]), module.wheel_derivatives[1]))
    {
      return false;
    }
  }
  return at_most(std::hypot(sample.velocity[0], sample.velocity[1]), bounds.planar[0]) &&
         at_most(std::abs(sample.velocity[2]), bounds.angular[0]);
}

bool evaluate_trajectory(
  const Trajectory & trajectory, double phase_s, ReferenceJet & output) noexcept
{
  double local_s = 0.0;
  const auto * segment = locate(trajectory, phase_s, local_s);
  return segment && evaluate_reference(*segment, local_s, output);
}

bool sample_trajectory(
  const Trajectory & trajectory, const Phase & phase, Sample & output) noexcept
{
  Phase local = phase;
  const auto * segment = locate(trajectory, phase.position_s, local.position_s);
  return segment && sample_reference(*segment, local, output);
}

StopResult begin_trajectory_stop(
  const Trajectory & trajectory, double phase_s, const Limits & limits) noexcept
{
  ReferenceJet jet{};
  std::size_t index = 0U;
  if (!evaluate_trajectory(trajectory, phase_s, jet) ||
    !locate_index(trajectory, phase_s, index))
  {
    return {};
  }
  // Only the domain from the current segment onward can still be reached while stopping.
  const auto stopping = conservative_stop_duration(trajectory.remaining[index], limits);
  if (!stopping) {return {StopStatus::outside_stop_domain, std::nullopt};}
  if (stationary(jet)) {return {StopStatus::already_stopped, PhaseStop{phase_s, 0.0}};}
  if (*stopping == 0.0 || static_cast<long double>(*stopping) / 2.0L >
    static_cast<long double>(trajectory.duration_s) - phase_s)
  {
    return {StopStatus::outside_stop_domain, std::nullopt};
  }
  return {StopStatus::ready, PhaseStop{phase_s, *stopping}};
}

bool sample_trajectory_stop(
  const Trajectory & trajectory, const PhaseStop & stop, double elapsed_s, Sample & output) noexcept
{
  const auto phase = evaluate_stop(stop, elapsed_s);
  return phase && sample_trajectory(trajectory, *phase, output);
}
}  // namespace ctrl_swerve::coordinated
