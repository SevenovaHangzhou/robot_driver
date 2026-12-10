#include "ctrl_rolling_trajectory/rolling_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ctrl_rolling_trajectory/cubic_hermite.hpp"

namespace ctrl_rolling_trajectory
{
namespace
{

JointPoint copyPoint(const PointView & input) noexcept
{
  JointPoint point;
  point.time_ns = input.time_ns;
  std::copy_n(input.positions, kAxisCount, point.positions.begin());
  std::copy_n(input.velocities, kAxisCount, point.velocities.begin());
  return point;
}

bool sampleSegment(
  const JointPoint & start, const JointPoint & end, std::uint64_t time_ns,
  JointPoint & point) noexcept
{
  const auto duration_ns = end.time_ns - start.time_ns;
  const double duration = static_cast<double>(duration_ns) * 1.0e-9;
  const double phase =
    static_cast<double>(time_ns - start.time_ns) / static_cast<double>(duration_ns);
  point.time_ns = time_ns;
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    CubicHermite segment;
    ScalarKinematicState state;
    if (
      !buildCubicHermite(
        start.positions[axis], start.velocities[axis], end.positions[axis], end.velocities[axis],
        duration, segment) ||
      !sampleCubicHermite(segment, phase, state)) {
      return false;
    }
    point.positions[axis] = state.position;
    point.velocities[axis] = state.velocity;
  }
  return true;
}

void describeLimit(
  BufferRejection * rejection, const SegmentCheckResult & result, std::size_t segment,
  const JointPoint & start, const JointPoint & end, const DynamicEnvelope & envelope,
  const SegmentExtrema & extrema, const StoppingEnvelope * stopping = nullptr) noexcept
{
  if (rejection == nullptr || result.axis >= kAxisCount) {
    return;
  }
  *rejection = BufferRejection{result.code, result.axis, segment, start.time_ns, end.time_ns};
  const auto & bounds = envelope.axes[result.axis];
  const auto & values = extrema.axes[result.axis];
  const auto set = [rejection](LimitQuantity quantity, double value, double limit) {
    rejection->quantity = quantity;
    rejection->value = value;
    rejection->limit = limit;
  };
  const double lower = bounds.position_lower + bounds.position_margin_lower;
  const double upper = bounds.position_upper - bounds.position_margin_upper;
  switch (result.code) {
    case RejectCode::kPositionLimit:
      if (values.position_min < lower) {
        set(LimitQuantity::kPositionLower, values.position_min, lower);
      } else {
        set(LimitQuantity::kPositionUpper, values.position_max, upper);
      }
      break;
    case RejectCode::kVelocityLimit:
      if (values.velocity_positive > bounds.velocity_positive) {
        set(LimitQuantity::kVelocityPositive, values.velocity_positive, bounds.velocity_positive);
      } else {
        set(LimitQuantity::kVelocityNegative, values.velocity_negative, bounds.velocity_negative);
      }
      break;
    case RejectCode::kAccelerationLimit:
      if (values.acceleration_positive > bounds.acceleration_positive) {
        set(
          LimitQuantity::kAccelerationPositive, values.acceleration_positive,
          bounds.acceleration_positive);
      } else {
        set(
          LimitQuantity::kAccelerationNegative, values.acceleration_negative,
          bounds.acceleration_negative);
      }
      break;
    case RejectCode::kNotStoppingViable:
      if (stopping != nullptr) {
        if (stopping->lower_positions[result.axis] < lower) {
          set(LimitQuantity::kStoppingLower, stopping->lower_positions[result.axis], lower);
        } else {
          set(LimitQuantity::kStoppingUpper, stopping->upper_positions[result.axis], upper);
        }
      }
      break;
    default:
      break;
  }
}

}  // namespace

bool RollingBuffer::configure(
  const BufferConfiguration & configuration, const DynamicEnvelope & envelope) noexcept
{
  if (configuration.capacity == 1U || configuration.max_horizon_ns == 0U) {
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (
      !std::isfinite(configuration.splice_position_tolerance[axis]) ||
      !std::isfinite(configuration.splice_velocity_tolerance[axis]) ||
      configuration.splice_position_tolerance[axis] < 0.0 ||
      configuration.splice_velocity_tolerance[axis] < 0.0) {
      return false;
    }
  }
  if (!limit_checker_.configure(envelope)) {
    return false;
  }
  try {
    image_.points.reserve(configuration.capacity);
  } catch (...) {
    return false;
  }
  configuration_ = configuration;
  clear();
  return true;
}

void RollingBuffer::clear() noexcept
{
  image_.points.clear();
  image_.point_count = 0U;
  image_.generation = 0U;
  image_.earliest_changed_ns = 0U;
  image_.final = false;
  anchor_ = JointPoint{};
}

bool RollingBuffer::reset(const JointPoint & anchor) noexcept
{
  if (!limit_checker_.configured() || anchor.time_ns != 0U) {
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    const auto & limits = limit_checker_.envelope().axes[axis];
    if (
      !std::isfinite(anchor.positions[axis]) || anchor.velocities[axis] != 0.0 ||
      anchor.positions[axis] < limits.position_lower + limits.position_margin_lower ||
      anchor.positions[axis] > limits.position_upper - limits.position_margin_upper) {
      return false;
    }
  }
  clear();
  anchor_ = anchor;
  return true;
}

RejectCode RollingBuffer::validateInput(const BatchView & batch) const noexcept
{
  if (batch.points == nullptr || batch.point_count < 2U) {
    return RejectCode::kInvalidShape;
  }
  if (configuration_.capacity != 0U && batch.point_count > configuration_.capacity) {
    return RejectCode::kCapacityExceeded;
  }
  for (std::size_t index = 0U; index < batch.point_count; ++index) {
    const auto & point = batch.points[index];
    if (
      point.positions == nullptr || point.velocities == nullptr ||
      point.position_count != kAxisCount || point.velocity_count != kAxisCount) {
      return RejectCode::kInvalidShape;
    }
    for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
      if (!std::isfinite(point.positions[axis]) || !std::isfinite(point.velocities[axis])) {
        return RejectCode::kNonFinite;
      }
    }
    if (index > 0U && point.time_ns <= batch.points[index - 1U].time_ns) {
      return RejectCode::kNonMonotonicTime;
    }
  }
  if (batch.final) {
    const auto & last = batch.points[batch.point_count - 1U];
    if (!std::all_of(
          last.velocities, last.velocities + kAxisCount, [](double v) { return v == 0.0; })) {
      return RejectCode::kFinalNotAtRest;
    }
  }
  return batch.points[0].time_ns == batch.replace_from_ns ? RejectCode::kNone
                                                          : RejectCode::kTimeGap;
}

RejectCode RollingBuffer::prepare(
  const BatchView & batch, const AdmissionContext & context, TrajectoryImage & candidate,
  BufferRejection * rejection) const noexcept
{
  if (rejection != nullptr) {
    *rejection = BufferRejection{};
  }
  const auto input_result = validateInput(batch);
  if (input_result != RejectCode::kNone) {
    return input_result;
  }
  if (image_.generation == std::numeric_limits<std::uint64_t>::max()) {
    return RejectCode::kSessionNotAccepting;
  }
  JointPoint splice = anchor_;
  std::size_t history_start = 0U;
  std::size_t prefix_count = 0U;
  if (image_.point_count == 0U) {
    if (batch.replace_from_ns != 0U) {
      return RejectCode::kTimeGap;
    }
    if (context.execution_time_ns != 0U) {
      return RejectCode::kLateReplace;
    }
  } else {
    if (batch.replace_from_ns < context.replaceable_from_ns) {
      return RejectCode::kLateReplace;
    }
    if (
      context.execution_time_ns < image_.points[0].time_ns ||
      context.execution_time_ns > image_.points[image_.point_count - 1U].time_ns ||
      !sampleTrajectoryImage(image_, batch.replace_from_ns, splice)) {
      return RejectCode::kTimeGap;
    }
    while (history_start + 1U < image_.point_count &&
           image_.points[history_start + 1U].time_ns <= context.execution_time_ns) {
      ++history_start;
    }
    while (history_start + prefix_count < image_.point_count &&
           image_.points[history_start + prefix_count].time_ns < batch.replace_from_ns) {
      ++prefix_count;
    }
  }
  const auto continuity = checkSpliceContinuity(
    splice, copyPoint(batch.points[0]), configuration_.splice_position_tolerance,
    configuration_.splice_velocity_tolerance);
  if (continuity != RejectCode::kNone) {
    return continuity;
  }
  if (
    prefix_count > std::numeric_limits<std::size_t>::max() - batch.point_count ||
    (configuration_.capacity != 0U && prefix_count > configuration_.capacity - batch.point_count)) {
    return RejectCode::kCapacityExceeded;
  }

  try {
    candidate.points.resize(prefix_count + batch.point_count);
  } catch (...) {
    return RejectCode::kCapacityExceeded;
  }
  candidate.point_count = prefix_count + batch.point_count;
  candidate.generation = image_.generation + 1U;
  candidate.final = batch.final;
  candidate.earliest_changed_ns = image_.generation > context.active_generation
                                    ? std::min(image_.earliest_changed_ns, batch.replace_from_ns)
                                    : batch.replace_from_ns;
  std::copy_n(image_.points.begin() + history_start, prefix_count, candidate.points.begin());
  // A continuous splice needs a single knot: the client first point is checked, never applied.
  candidate.points[prefix_count] = splice;
  for (std::size_t index = 1U; index < batch.point_count; ++index) {
    candidate.points[prefix_count + index] = copyPoint(batch.points[index]);
  }
  const auto horizon = validateHorizon(candidate, context);
  if (horizon != RejectCode::kNone) {
    return horizon;
  }
  // The prefix (including its shortened last cubic) is unchanged. Validate only the new suffix.
  for (std::size_t index = prefix_count; index + 1U < candidate.point_count; ++index) {
    SegmentExtrema extrema;
    const auto direct =
      limit_checker_.checkSegment(candidate.points[index], candidate.points[index + 1U], extrema);
    if (direct.code != RejectCode::kNone) {
      describeLimit(
        rejection, direct, index - prefix_count, candidate.points[index],
        candidate.points[index + 1U], limit_checker_.envelope(), extrema);
      return direct.code;
    }
    StoppingEnvelope stopping;
    const auto viable = limit_checker_.checkStoppingViability(extrema, stopping);
    if (viable.code != RejectCode::kNone) {
      describeLimit(
        rejection, viable, index - prefix_count, candidate.points[index],
        candidate.points[index + 1U], limit_checker_.envelope(), extrema, &stopping);
      return viable.code;
    }
  }
  return RejectCode::kNone;
}

RejectCode RollingBuffer::commit(
  const TrajectoryImage & candidate, const AdmissionContext & context) noexcept
{
  if (candidate.earliest_changed_ns < context.replaceable_from_ns) {
    return RejectCode::kLateReplace;
  }
  const auto horizon = validateHorizon(candidate, context);
  if (horizon != RejectCode::kNone) {
    return horizon;
  }
  if (
    (configuration_.capacity != 0U && candidate.point_count > configuration_.capacity) ||
    candidate.point_count > candidate.points.size()) {
    return RejectCode::kCapacityExceeded;
  }
  try {
    copyTrajectoryImageEffective(candidate, image_);
  } catch (...) {
    return RejectCode::kCapacityExceeded;
  }
  return RejectCode::kNone;
}

RejectCode RollingBuffer::validateHorizon(
  const TrajectoryImage & candidate, const AdmissionContext & context) const noexcept
{
  if (
    candidate.points[0].time_ns > context.execution_time_ns ||
    candidate.points[candidate.point_count - 1U].time_ns < context.execution_time_ns) {
    return RejectCode::kTimeGap;
  }
  const auto horizon =
    candidate.points[candidate.point_count - 1U].time_ns - context.execution_time_ns;
  if (!context.priming && horizon <= context.minimum_horizon_ns) {
    return RejectCode::kInsufficientHorizon;
  }
  return horizon > configuration_.max_horizon_ns ? RejectCode::kHorizonExceeded : RejectCode::kNone;
}

bool sampleTrajectoryImage(
  const TrajectoryImage & image, std::uint64_t time_ns, JointPoint & point) noexcept
{
  MonotonicTrajectoryCursor cursor;
  return sampleTrajectoryImageMonotonic(image, time_ns, cursor, point);
}

bool sampleTrajectoryImageMonotonic(
  const TrajectoryImage & image, std::uint64_t time_ns, MonotonicTrajectoryCursor & cursor,
  JointPoint & point, std::size_t * segment_advances) noexcept
{
  if (
    image.point_count == 0U || image.point_count > image.points.size() ||
    time_ns < image.points[0].time_ns || time_ns > image.points[image.point_count - 1U].time_ns) {
    return false;
  }
  const bool reset = !cursor.initialized || cursor.generation != image.generation ||
                     time_ns < cursor.last_time_ns || cursor.point_index >= image.point_count;
  std::size_t index = reset ? 0U : cursor.point_index;
  std::size_t advances = 0U;
  if (reset || (index + 1U < image.point_count && image.points[index + 1U].time_ns <= time_ns)) {
    const auto first = image.points.begin() + index;
    const auto upper = std::upper_bound(
      first, image.points.begin() + image.point_count, time_ns,
      [](std::uint64_t time, const JointPoint & knot) { return time < knot.time_ns; });
    const auto next = static_cast<std::size_t>(upper - image.points.begin() - 1);
    advances = next - index;
    index = next;
  }
  if (time_ns == image.points[index].time_ns) {
    point = image.points[index];
  } else if (
    index + 1U >= image.point_count ||
    !sampleSegment(image.points[index], image.points[index + 1U], time_ns, point)) {
    return false;
  }
  cursor.point_index = index;
  cursor.generation = image.generation;
  cursor.last_time_ns = time_ns;
  cursor.initialized = true;
  if (segment_advances != nullptr) {
    *segment_advances = advances;
  }
  return true;
}

}  // namespace ctrl_rolling_trajectory
