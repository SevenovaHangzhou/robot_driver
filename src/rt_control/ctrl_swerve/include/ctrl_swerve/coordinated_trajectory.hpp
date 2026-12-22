#ifndef CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_
#define CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_

#include <cmath>
#include <cstdint>
#include <limits>

#include "ctrl_swerve/coordinated_reference.hpp"

namespace ctrl_swerve::coordinated
{
inline constexpr std::size_t kMaximumTrajectorySegments = 16U;
// Internal storage for a retained prefix plus an entire replacement packet.
inline constexpr std::size_t kImageSegments = 2U * kMaximumTrajectorySegments;

// Wire coefficients are ascending powers of u = local phase / duration_s.
// Arrays of steering values are in physical module1..4 order, never nearest-angle flipped.
struct PolynomialSegment
{
  // motion: body twist polynomials, steering follows the centred-wheel model.
  // steer: body twist identically zero (no wheel rolls); module i follows
  // steering_coefficients[i] (rad, powers of u). Used for synchronized in-place steering.
  enum class Kind : std::uint8_t { motion = 0, steer = 1 };
  Kind kind{Kind::motion};
  double duration_s{0.0};
  std::array<Polynomial, 3> velocity_coefficients{};
  std::array<double, kSwerveModuleCount> steering_angle{};
  std::array<double, kSwerveModuleCount> steering_rate{};
  std::array<double, kSwerveModuleCount> steering_acceleration{};
  std::array<Polynomial, kSwerveModuleCount> steering_coefficients{};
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
  std::array<Reference, kImageSegments> segments{};
  // End of the visible interval. A clipped reference keeps its original duration.
  std::array<double, kImageSegments> segment_end_s{};
  std::size_t count{0U};
  double duration_s{0.0};
  double track_end_s{0.0};
  ReferenceBounds envelope{};
  // remaining[i] bounds segments i..count-1: a stop that starts in segment i only has to
  // cover that remaining domain (a constant hold after a transition is exact and tight).
  std::array<ReferenceBounds, kImageSegments> remaining{};
};

// Keep whole-nanosecond seams on the same representation as the plan clock. Only
// remove floating-point roundoff. Fractional-nanosecond durations remain unchanged.
inline double plan_seconds(double seconds) noexcept
{
  const double ns = seconds * 1e9;
  const double nearest = std::round(ns);
  return std::abs(ns - nearest) <= 4 * std::numeric_limits<double>::epsilon() * std::abs(ns)
           ? nearest / 1e9
           : seconds;
}

struct Timeline
{
  struct Owner
  {
    std::int64_t start_ns{};
    std::uint64_t sequence{};
  };
  Trajectory path{};
  std::array<Owner, kImageSegments> owners{};
  double phase(std::int64_t now) const noexcept
  {
    return static_cast<double>(now - owners[0].start_ns) / 1e9;
  }
};

// Returns the left-hand reference at the splice, even at an existing command start.
[[nodiscard]] bool predecessor(const Timeline & image, std::int64_t at, Sample & output) noexcept;
enum class SpliceStatus { ready, capacity, invalid };
[[nodiscard]] SpliceStatus splice(
  const Timeline & base, std::int64_t now, Timeline::Owner edit, const Trajectory & suffix,
  Timeline & output) noexcept;

// Prepares coefficients and charts without computing or certifying an envelope.
// Failure leaves output unchanged; a prepared reference is not yet admitted.
[[nodiscard]] BuildStatus prepare_polynomial_reference(
  const Geometry & geometry, const PolynomialSegment & segment, const Limits & limits,
  Reference & output) noexcept;
[[nodiscard]] BuildStatus check_reference_bounds(
  const Geometry & geometry, const ReferenceBounds & bounds, const Limits & limits) noexcept;
[[nodiscard]] BuildStatus admit_trajectory_with_bounds(
  const Geometry & geometry, const TrajectoryRequest & request,
  const std::array<ReferenceBounds, kMaximumTrajectorySegments> & bounds, const Limits & limits,
  Trajectory & output) noexcept;

// Worker only: fixed-budget interval admission. Every failure leaves output unchanged.
// A polynomial Reference has duration_s == transition_s and an unfrozen terminal jet.
[[nodiscard]] BuildStatus admit_polynomial_reference(
  const Geometry & geometry, const PolynomialSegment & segment, const Limits & limits,
  Reference & output) noexcept;
[[nodiscard]] BuildStatus admit_trajectory(
  const Geometry & geometry, const TrajectoryRequest & request, const Limits & limits,
  Trajectory & output) noexcept;
// Worker only: chains already admitted segments (continuity is the caller's proof), fills
// timing, the full envelope and the remaining-domain envelopes. No stop-domain check.
[[nodiscard]] bool assemble_trajectory(
  const Reference * segments, std::size_t count, double track_end_s, Trajectory & output) noexcept;

// TRACK-only monitoring (phase rate 1); these functions do not compute interval bounds.
[[nodiscard]] bool trajectory_segment_index(
  const Trajectory & trajectory, double phase_s, std::size_t & index) noexcept;
[[nodiscard]] bool sample_within_bounds(
  const Sample & sample, const ReferenceBounds & bounds) noexcept;

// RT: at a seam the following segment owns the sample; the final endpoint uses its true jet.
[[nodiscard]] bool evaluate_trajectory(
  const Trajectory & trajectory, double phase_s, ReferenceJet & output) noexcept;
[[nodiscard]] bool sample_trajectory(
  const Trajectory & trajectory, const Phase & phase, Sample & output) noexcept;

// Uses the full-domain envelope, not new interval checks or per-wheel stop laws.
[[nodiscard]] StopResult begin_trajectory_stop(
  const Trajectory & trajectory, double phase_s, const Limits & limits) noexcept;
[[nodiscard]] bool sample_trajectory_stop(
  const Trajectory & trajectory, const PhaseStop & stop, double elapsed_s,
  Sample & output) noexcept;
}  // namespace ctrl_swerve::coordinated

#endif  // CTRL_SWERVE__COORDINATED_TRAJECTORY_HPP_
