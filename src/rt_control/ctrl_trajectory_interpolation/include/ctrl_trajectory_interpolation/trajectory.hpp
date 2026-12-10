#ifndef CTRL_TRAJECTORY_INTERPOLATION__TRAJECTORY_HPP_
#define CTRL_TRAJECTORY_INTERPOLATION__TRAJECTORY_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <vector>

namespace ctrl_trajectory_interpolation
{
// Resource budgets are supplied by the caller; they are not hardware defaults.
struct ResourceLimits
{
  std::size_t max_joints;
  std::size_t max_points;
  std::size_t max_spline_coefficients;
  std::size_t max_time_grid_points;
};

struct PointTrajectory
{
  std::size_t joints;
  std::vector<double> times;  // seconds, starting at zero
  // Point-major, joint-minor. Units and joint mapping belong to the caller.
  std::vector<double> positions, velocities, accelerations;
};

struct CubicBSpline
{
  std::size_t dimensions;
  std::vector<double> knots;         // full knot vector; no implicit endpoint padding
  std::vector<double> coefficients;  // coefficient-major, dimension-minor
};

struct TimeOptTrajectory
{
  CubicBSpline path;
  CubicBSpline squared_speed;
  std::vector<double> progress_grid;  // strictly increasing, spans [0, 1]
  double time_tolerance_seconds;      // numerical inversion/integration tolerance
};

struct StateView
{
  double * positions;
  double * velocities;
  double * accelerations;
  std::size_t joints;
};

enum class SampleStatus {
  Ok,
  NotPrepared,
  InvalidTime,
  OutsideDomain,
  InvalidOutput,
  NumericalFailure
};

struct PointExtrema
{
  double position_min, position_max;
  double velocity_min, velocity_max;
  double acceleration_min, acceleration_max;
};

struct PointSegmentView
{
  double begin_seconds, end_seconds;
  // Six ascending coefficients per joint, with u=(t-begin)/(end-begin).
  // The immutable prepared owner must remain alive and unmoved while using this view.
  const std::array<double, 6> * coefficients;
  std::size_t joints;
};

// Shared Horner evaluator for immutable original coefficients or copied windows.
// No fitting, time quantization, allocation, locking or extrapolation.
SampleStatus sample_point_segment(const PointSegmentView &, double seconds, StateView) noexcept;

struct PointCriticalTimes
{
  // The shared root isolator also retains near-zero stationary candidates:
  // at most 29 + 13 + 5 candidates for q/v/a, plus the two exact endpoints.
  std::array<double, 49> seconds{};
  std::size_t count{};
};

// Sorted unique times covering the actual polynomial's q/v/a extrema on the
// closed segment, including exact endpoints and conservative root candidates.
// Uses the original coefficients; no fitting, allocation, locks or exceptions.
// Returns false with output.count == 0 for invalid/nonfinite input or arithmetic.
bool point_critical_times(
  const PointSegmentView &, std::size_t joint, PointCriticalTimes & output) noexcept;

// Immutable after preparation; shared const sampling is reentrant. Construct, move,
// replace and destroy only outside the RT thread, with lifetime managed by the owner.
class PreparedTrajectory
{
public:
  PreparedTrajectory() noexcept;
  ~PreparedTrajectory();
  PreparedTrajectory(PreparedTrajectory &&) noexcept;
  PreparedTrajectory & operator=(PreparedTrajectory &&) noexcept;
  PreparedTrajectory(const PreparedTrajectory &) = delete;
  PreparedTrajectory & operator=(const PreparedTrajectory &) = delete;

  // Non-RT: validate, allocate and precompute. Throws invalid_argument on bad input.
  // A 100 Hz profile passes max_interval_seconds=0.01 (short final interval allowed).
  // Linear requires q only; cubic requires q/v; quintic requires q/v/a. All other
  // derivative arrays must be empty. Returned derivatives always match the curve.
  static PreparedTrajectory linear(
    const PointTrajectory &, double max_interval_seconds, const ResourceLimits &);
  static PreparedTrajectory cubic(
    const PointTrajectory &, double max_interval_seconds, const ResourceLimits &);
  static PreparedTrajectory quintic(
    const PointTrajectory &, double max_interval_seconds, const ResourceLimits &);
  static PreparedTrajectory timeopt(const TimeOptTrajectory &, const ResourceLimits &);

  // RT: no allocation, locks, IO or exceptions. Never extrapolates or invents a hold.
  // Interior knots use the right segment; the final endpoint uses the left segment.
  // Linear velocity and cubic acceleration can jump at knots; endpoints are not zeroed.
  // On non-Ok the caller must discard the output (it can be partially written).
  // Output buffers must be writable, non-overlapping and each have joints() entries.
  SampleStatus sample(double seconds, StateView output) const noexcept;
  double duration() const noexcept;
  std::size_t joints() const noexcept;
  // Owned Impl and vector capacities, excluding this object's sizeof and allocator
  // overhead. Lets a non-RT queue charge retained tasks to its memory budget.
  // Returns zero for an empty/moved-from object; no allocation or mutation.
  std::size_t storage_bytes() const noexcept;

  // Actual prepared point-polynomial extrema on a closed segment, including both
  // endpoint derivatives. Bounded derivative-root isolation; no allocation.
  // Native TimeOpt has no point segments and is deliberately unsupported here.
  std::size_t point_segments() const noexcept;
  bool point_segment(std::size_t segment, PointSegmentView &) const noexcept;
  bool point_extrema(std::size_t segment, std::size_t joint, PointExtrema &) const noexcept;

private:
  friend class PointTrajectoryBuilder;
  struct Impl;
  std::unique_ptr<const Impl> impl_;
  explicit PreparedTrajectory(std::unique_ptr<const Impl>) noexcept;
};

// Non-RT, single-owner preparation. Construction owns the input, validates its
// shape/finite values/time grid and reserves all coefficient storage. It does not
// construct polynomial coefficients. Construction is not covered by the step budget.
// Keep admission outside the RT thread; a segment budget is not a WCET guarantee.
class PointTrajectoryBuilder
{
public:
  // degree is 1 (q), 3 (q/v), or 5 (q/v/a), with the same input contract as the
  // synchronous PreparedTrajectory factories. Pass std::move(input) to avoid copying.
  PointTrajectoryBuilder(
    PointTrajectory, double max_interval_seconds, const ResourceLimits &, unsigned degree);
  ~PointTrajectoryBuilder();
  PointTrajectoryBuilder(PointTrajectoryBuilder &&) noexcept;
  PointTrajectoryBuilder & operator=(PointTrajectoryBuilder &&) noexcept;
  PointTrajectoryBuilder(const PointTrajectoryBuilder &) = delete;
  PointTrajectoryBuilder & operator=(const PointTrajectoryBuilder &) = delete;

  // Non-RT preflight estimate with input capacities equal to their logical sizes.
  // Includes both Impl objects, input arrays, copied times and all coefficients;
  // excludes sizeof(PointTrajectoryBuilder) and allocator overhead. Throws on
  // invalid dimensions/degree or size arithmetic overflow, without allocating.
  static std::size_t estimated_storage_bytes(
    std::size_t joints, std::size_t points, unsigned degree);
  // Actual owned capacities with the same accounting boundary. Input capacities
  // larger than their sizes can exceed the estimate and must be charged by the owner.
  // After finish the transferred immutable curve is no longer included.
  std::size_t storage_bytes() const noexcept;

  // Generate at most max_segments complete all-joint segments, without allocation
  // on the successful path. Zero budget makes no progress. Numerical failure throws
  // invalid_argument and permanently invalidates this builder; no partial curve escapes.
  std::size_t step(std::size_t max_segments);
  std::size_t completed_segments() const noexcept;
  std::size_t total_segments() const noexcept;
  bool done() const noexcept;
  // Only completed segments are visible. Views remain valid until finish/destruction;
  // after finish their lifetime belongs to the returned immutable trajectory.
  bool point_segment(std::size_t, PointSegmentView &) const noexcept;
  bool point_extrema(std::size_t segment, std::size_t joint, PointExtrema &) const noexcept;
  // Throws unless every segment completed successfully; may be called only once.
  PreparedTrajectory finish();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_trajectory_interpolation
#endif  // CTRL_TRAJECTORY_INTERPOLATION__TRAJECTORY_HPP_
