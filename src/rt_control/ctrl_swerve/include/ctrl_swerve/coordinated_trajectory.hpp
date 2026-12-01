#ifndef CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_
#define CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_

#include "ctrl_swerve/coordinated_reference.hpp"

namespace ctrl_swerve::coordinated
{
inline constexpr std::size_t kMaximumTrajectorySegments = 16U;

// Wire coefficients are ascending powers of u = local phase / duration_s.
// Arrays of steering values are in physical module1..4 order, never nearest-angle flipped.
struct PolynomialSegment
{
  double duration_s{0.0};
  std::array<Polynomial, 3> velocity_coefficients{};
  std::array<double, kSwerveModuleCount> steering_angle{};
  std::array<double, kSwerveModuleCount> steering_rate{};
  std::array<double, kSwerveModuleCount> steering_acceleration{};
};

struct TrajectoryRequest
{
  std::array<PolynomialSegment, kMaximumTrajectorySegments> segments{};
  std::size_t count{0U};
  double track_end_s{0.0};
};

// Immutable after worker admission. All transmitted geometry, including the stopping
// reserve, is retained without changing coefficients, durations, or branch choices.
struct Trajectory
{
  std::array<Reference, kMaximumTrajectorySegments> segments{};
  std::array<double, kMaximumTrajectorySegments> segment_end_s{};
  std::size_t count{0U};
  double duration_s{0.0};
  double track_end_s{0.0};
  ReferenceBounds envelope{};
};

// Worker only: fixed-budget interval admission. Every failure leaves output unchanged.
// A polynomial Reference has duration_s == transition_s and an unfrozen terminal jet.
[[nodiscard]] BuildStatus admit_polynomial_reference(
  const Geometry & geometry, const PolynomialSegment & segment,
  const Limits & limits, Reference & output) noexcept;
[[nodiscard]] BuildStatus admit_trajectory(
  const Geometry & geometry, const TrajectoryRequest & request,
  const Limits & limits, Trajectory & output) noexcept;

// RT: at a seam the following segment owns the sample; the final endpoint uses its true jet.
[[nodiscard]] bool evaluate_trajectory(
  const Trajectory & trajectory, double phase_s, ReferenceJet & output) noexcept;
[[nodiscard]] bool sample_trajectory(
  const Trajectory & trajectory, const Phase & phase, Sample & output) noexcept;

// Uses the full-domain envelope, not new interval checks or per-wheel stop laws.
[[nodiscard]] StopResult begin_trajectory_stop(
  const Trajectory & trajectory, double phase_s, const Limits & limits) noexcept;
[[nodiscard]] bool sample_trajectory_stop(
  const Trajectory & trajectory, const PhaseStop & stop, double elapsed_s, Sample & output) noexcept;
}  // namespace ctrl_swerve::coordinated

#endif  // CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_
