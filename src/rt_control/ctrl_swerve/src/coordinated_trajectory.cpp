#include "ctrl_swerve/coordinated_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
bool same(double a, double b) noexcept
{
  constexpr double tolerance = 128.0 * std::numeric_limits<double>::epsilon();
  return std::isfinite(a) && std::isfinite(b) &&
         std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

bool continuous(const ReferenceJet & left, const ReferenceJet & right) noexcept
{
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    if (!same(left.velocity[axis], right.velocity[axis]) ||
      !same(left.velocity_d1[axis], right.velocity_d1[axis]) ||
      !same(left.velocity_d2[axis], right.velocity_d2[axis]))
    {
      return false;
    }
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    if (!same(left.modules[i].angle, right.modules[i].angle) ||
      !same(left.modules[i].angle_d1, right.modules[i].angle_d1) ||
      !same(left.modules[i].angle_d2, right.modules[i].angle_d2))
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

const Reference * locate(const Trajectory & trajectory, double phase_s, double & local_s) noexcept
{
  if (trajectory.count == 0U || trajectory.count > kMaximumTrajectorySegments ||
    !std::isfinite(trajectory.duration_s) || trajectory.duration_s <= 0.0 ||
    !std::isfinite(phase_s) || phase_s < 0.0 || phase_s > trajectory.duration_s)
  {
    return nullptr;
  }
  double start = 0.0;
  for (std::size_t i = 0; i < trajectory.count; ++i) {
    const double end = trajectory.segment_end_s[i];
    if (phase_s < end || i + 1U == trajectory.count) {
      const auto & segment = trajectory.segments[i];
      // Cumulative addition/subtraction can round by an ulp at a boundary. The
      // transmitted local duration remains the polynomial's normalization time.
      local_s = phase_s == end ? segment.duration_s :
        std::min(phase_s - start, segment.duration_s);
      return &segment;
    }
    start = end;
  }
  return nullptr;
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

BuildStatus admit_trajectory(
  const Geometry & geometry, const TrajectoryRequest & request,
  const Limits & limits, Trajectory & output) noexcept
{
  if (request.count == 0U || request.count > kMaximumTrajectorySegments ||
    !std::isfinite(request.track_end_s) || request.track_end_s < 0.0)
  {
    return BuildStatus::invalid_input;
  }
  Trajectory result{};
  result.count = request.count;
  result.track_end_s = request.track_end_s;
  for (std::size_t i = 0; i < request.count; ++i) {
    auto & segment = result.segments[i];
    const auto status = admit_polynomial_reference(geometry, request.segments[i], limits, segment);
    if (status != BuildStatus::ready) {return status;}
    const double end = result.duration_s + segment.duration_s;
    if (!std::isfinite(end) || end <= result.duration_s) {return BuildStatus::invalid_input;}
    result.duration_s = end;
    result.segment_end_s[i] = end;
    if (i == 0U) {
      result.envelope = segment.envelope;
    } else {
      ReferenceJet initial{};
      if (!evaluate_reference(segment, 0.0, initial)) {return BuildStatus::unresolved_bounds;}
      if (!continuous(result.segments[i - 1U].terminal, initial)) {
        return BuildStatus::needs_reorientation;
      }
      merge_bounds(result.envelope, segment.envelope);
    }
  }
  if (result.track_end_s > result.duration_s) {return BuildStatus::invalid_input;}
  const auto stopping = conservative_stop_duration(result.envelope, limits);
  if (!stopping || static_cast<long double>(*stopping) / 2.0L >
    static_cast<long double>(result.duration_s) - result.track_end_s)
  {
    return BuildStatus::outside_stop_domain;
  }
  output = result;
  return BuildStatus::ready;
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
  if (!evaluate_trajectory(trajectory, phase_s, jet)) {return {};}
  const auto stopping = conservative_stop_duration(trajectory.envelope, limits);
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
