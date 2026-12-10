#include "ctrl_rolling_trajectory/rolling_execution.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_rolling_trajectory
{

bool RollingExecution::configure(
  const RollingExecutionConfiguration & configuration, const DynamicEnvelope & envelope,
  RollingSampleSource source) noexcept
{
  if (active_.load(std::memory_order_acquire)) {
    return false;
  }
  const auto & guard = configuration.scheduling_guard;
  StopTrajectory stop;
  if (
    configuration.nominal_period_ns == 0U ||
    configuration.maximum_period_ns < configuration.nominal_period_ns ||
    configuration.update_timeout_ns < configuration.maximum_period_ns ||
    configuration.replace_lead_ns == 0U || guard.one_cycle_detection_ns == 0U ||
    guard.stop_time_growth_ns == 0U || guard.non_rt_to_rt_visibility_ns == 0U ||
    guard.period_quantization_ns == 0U || !stop.configure(envelope)) {
    return false;
  }
  long double growth = 1.0L;
  for (const auto & axis : envelope.axes) {
    growth = std::max(
      growth, static_cast<long double>(axis.acceleration_positive) /
                static_cast<long double>(axis.stop_acceleration_positive));
    growth = std::max(
      growth, static_cast<long double>(axis.acceleration_negative) /
                static_cast<long double>(axis.stop_acceleration_negative));
  }
  if (!std::isfinite(growth)) {
    return false;
  }
  configuration_ = configuration;
  envelope_ = envelope;
  source_ = source;
  stop_time_growth_ratio_ = growth;
  configured_ = true;
  return true;
}

bool RollingExecution::activate(
  const JointPoint & held_command, const std::array<double, kAxisCount> & actual_positions,
  const std::array<double, kAxisCount> & takeover_tolerances) noexcept
{
  if (!configured_ || active_.load(std::memory_order_acquire) || !desiredIsValid(held_command)) {
    return false;
  }
  for (std::size_t axis = 0U; axis < kAxisCount; ++axis) {
    if (
      held_command.velocities[axis] != 0.0 || !std::isfinite(actual_positions[axis]) ||
      !std::isfinite(takeover_tolerances[axis]) || takeover_tolerances[axis] < 0.0 ||
      std::abs(actual_positions[axis] - held_command.positions[axis]) > takeover_tolerances[axis]) {
      return false;
    }
  }
  StopTrajectory stop;
  if (!stop.configure(envelope_)) {
    return false;
  }
  // Keep the internal epoch monotonic across activations so a previous completed publication
  // cannot look current before the new execution thread publishes its first state.
  const auto epoch = view_.session_epoch;
  if (epoch == std::numeric_limits<std::uint64_t>::max()) {
    return false;
  }
  view_ = RollingExecutionView{};
  view_.session_epoch = epoch + 1U;
  view_.desired = held_command;
  view_.desired.time_ns = 0U;
  active_trajectory_ = nullptr;
  sampling_cursor_.reset();
  stop_trajectory_ = stop;
  stop_elapsed_ns_ = 0U;
  last_arrival_ns_ = 0U;
  storeLiveProgress();
  active_.store(true, std::memory_order_release);
  return true;
}

void RollingExecution::deactivate() noexcept
{
  active_.store(false, std::memory_order_release);
  view_.session_state = SessionState::kTerminated;
  view_.stop_reason = StopReason::kControllerDeactivated;
  active_trajectory_ = nullptr;
  storeLiveProgress();
}

bool RollingExecution::startSession(
  std::uint64_t session_epoch, std::uint64_t publication_floor, std::int64_t start_ros_ns) noexcept
{
  if (
    !active_.load(std::memory_order_acquire) || session_epoch <= view_.session_epoch ||
    publication_floor == 0U ||
    (view_.session_state != SessionState::kNone && view_.session_state != SessionState::kHolding &&
     !(view_.session_state == SessionState::kPriming && view_.active_generation == 0U)) ||
    !desiredIsValid(view_.desired) ||
    !std::all_of(
      view_.desired.velocities.begin(), view_.desired.velocities.end(),
      [](double value) { return value == 0.0; })) {
    return false;
  }
  StopTrajectory stop;
  if (!stop.configure(envelope_)) {
    return false;
  }
  const auto hold = view_.desired;
  view_ = RollingExecutionView{};
  view_.session_epoch = session_epoch;
  view_.session_state = SessionState::kPriming;
  view_.desired = hold;
  view_.desired.time_ns = 0U;
  start_ros_ns_ = start_ros_ns;
  publication_floor_ = publication_floor;
  consumed_publication_ = publication_floor - 1U;
  active_trajectory_ = nullptr;
  sampling_cursor_.reset();
  stop_trajectory_ = stop;
  stop_elapsed_ns_ = 0U;
  last_arrival_ns_ = 0U;
  storeLiveProgress();
  return true;
}

bool RollingExecution::publishTrajectory(
  std::uint64_t session_epoch, const TrajectoryImage & image,
  std::uint64_t steady_arrival_ns) noexcept
{
  if (image.point_count < 2U || image.point_count > image.points.size()) {
    return false;
  }
  return trajectory_exchange_.publish(session_epoch, image, steady_arrival_ns);
}

std::uint64_t RollingExecution::latestPublicationSequence() const noexcept
{
  return trajectory_exchange_.latestPublicationSequence();
}

bool RollingExecution::tick(
  std::int64_t ros_now_ns, std::uint64_t steady_now_ns, std::int64_t period_ns,
  StopReason requested_stop) noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return false;
  }
  bool success = true;
  if (view_.session_state == SessionState::kPriming) {
    if (requested_stop != StopReason::kNone) {
      success = beginStop(requested_stop);
    } else if (ros_now_ns >= start_ros_ns_ && consumeLatest(true) == ConsumeResult::kInvalid) {
      success = beginStop(StopReason::kInternalInvariant);
    }
  } else if (view_.session_state == SessionState::kRunning) {
    if (requested_stop != StopReason::kNone) {
      success = beginStop(requested_stop);
    } else if (consumeLatest(false) == ConsumeResult::kInvalid) {
      success = beginStop(StopReason::kInternalInvariant);
    } else if (!validPeriod(period_ns)) {
      success = beginStop(StopReason::kClockAnomaly);
    } else if (active_trajectory_ == nullptr) {
      success = beginStop(StopReason::kInternalInvariant);
    } else if (
      source_.readiness != nullptr &&
      (requested_stop = source_.readiness(source_.context, view_.execution_time_ns)) !=
        StopReason::kNone) {
      // The public BUFFER_END reason is defined for a non-final stream. A final source
      // already contains its endpoint, so an unprepared ready queue is an internal failure.
      if (requested_stop == StopReason::kLowWater && active_trajectory_->final) {
        requested_stop = StopReason::kInternalInvariant;
      }
      success = beginStop(requested_stop);
    } else if (active_trajectory_->final) {
      success = advanceTrajectory(period_ns, true);
      if (!success) {
        success = beginStop(StopReason::kInternalInvariant);
      }
    } else if (elapsedExceeds(steady_now_ns, last_arrival_ns_, configuration_.update_timeout_ns)) {
      success = beginStop(StopReason::kUpdateTimeout);
    } else {
      std::uint64_t stop_duration_ns = 0U;
      if (!stopDuration(view_.desired, stop_duration_ns)) {
        success = beginStop(StopReason::kInternalInvariant);
      } else if (!hasSufficientStoppingHorizon(
                   view_.execution_time_ns, view_.buffered_until_ns, stop_duration_ns,
                   configuration_.scheduling_guard)) {
        success = beginStop(StopReason::kLowWater);
      } else {
        success = advanceTrajectory(period_ns, false);
        if (!success) {
          success = beginStop(StopReason::kInternalInvariant);
        }
      }
    }
  } else if (view_.session_state == SessionState::kStopping) {
    success = advanceStop(period_ns);
  } else if (
    view_.session_state == SessionState::kHolding || view_.session_state == SessionState::kNone) {
    view_.desired.velocities.fill(0.0);
  } else {
    success = false;
  }
  storeLiveProgress();
  return success && desiredIsValid(view_.desired);
}

RollingExecution::ConsumeResult RollingExecution::consumeLatest(bool priming) noexcept
{
  const auto * snapshot = trajectory_exchange_.acquire();
  if (snapshot == nullptr) {
    return ConsumeResult::kNoChange;
  }
  // acquire transfers the previously retained slot back to the producer. Even a stale
  // publication must not leave active_trajectory_ pointing into that now writable slot.
  active_trajectory_ = nullptr;
  if (
    snapshot->publication_sequence < publication_floor_ ||
    snapshot->publication_sequence <= consumed_publication_) {
    return priming ? ConsumeResult::kNoChange : ConsumeResult::kInvalid;
  }
  const auto & image = snapshot->trajectory;
  if (
    snapshot->session_epoch != view_.session_epoch || image.generation <= view_.active_generation ||
    image.point_count < 2U || image.point_count > image.points.size()) {
    return ConsumeResult::kInvalid;
  }
  if (priming) {
    if (view_.execution_time_ns != 0U || image.points[0U].time_ns != 0U) {
      return ConsumeResult::kInvalid;
    }
  } else {
    const bool initial_handoff = view_.execution_time_ns == 0U && image.earliest_changed_ns == 0U;
    if (
      image.points[0U].time_ns > view_.execution_time_ns ||
      image.points[image.point_count - 1U].time_ns < view_.execution_time_ns ||
      (image.earliest_changed_ns < view_.replaceable_from_ns && !initial_handoff)) {
      return ConsumeResult::kInvalid;
    }
  }
  JointPoint candidate;
  MonotonicTrajectoryCursor cursor;
  std::uint64_t boundary_ns = 0U;
  if (
    !sample(image, view_.execution_time_ns, cursor, candidate) ||
    !addTime(view_.execution_time_ns, configuration_.replace_lead_ns, boundary_ns)) {
    return ConsumeResult::kInvalid;
  }
  active_trajectory_ = &image;
  sampling_cursor_ = cursor;
  view_.desired = candidate;
  view_.active_generation = image.generation;
  view_.buffered_until_ns = image.points[image.point_count - 1U].time_ns;
  view_.replaceable_from_ns = boundary_ns;
  consumed_publication_ = snapshot->publication_sequence;
  last_arrival_ns_ = snapshot->arrival_time_ns;
  if (priming) {
    view_.session_state = SessionState::kRunning;
  }
  // Admission must see consumption even before the completed state is published.
  storeLiveProgress();
  return ConsumeResult::kAccepted;
}

bool RollingExecution::beginStop(StopReason reason) noexcept
{
  if (
    view_.session_state == SessionState::kStopping ||
    view_.session_state == SessionState::kHolding) {
    return true;
  }
  if (
    view_.session_state != SessionState::kPriming &&
    view_.session_state != SessionState::kRunning) {
    return false;
  }
  if (view_.stop_reason == StopReason::kNone) {
    view_.stop_reason = reason;
  }
  if (!stop_trajectory_.begin(view_.desired)) {
    return false;
  }
  stop_elapsed_ns_ = 0U;
  if (stop_trajectory_.state() == StopTrajectoryState::kHolding) {
    JointPoint terminal;
    if (!stop_trajectory_.sample(0U, terminal) || !desiredIsValid(terminal)) {
      return false;
    }
    view_.desired = terminal;
    view_.session_state = SessionState::kHolding;
  } else {
    view_.session_state = SessionState::kStopping;
  }
  return true;
}

bool RollingExecution::advanceStop(std::int64_t period_ns) noexcept
{
  const auto increment_ns = view_.stop_reason != StopReason::kClockAnomaly && validPeriod(period_ns)
                              ? static_cast<std::uint64_t>(period_ns)
                              : configuration_.nominal_period_ns;
  std::uint64_t elapsed_ns = 0U;
  std::uint64_t execution_ns = 0U;
  if (
    !addTime(stop_elapsed_ns_, increment_ns, elapsed_ns) ||
    !addTime(view_.execution_time_ns, increment_ns, execution_ns)) {
    return false;
  }
  JointPoint candidate;
  if (!stop_trajectory_.sample(elapsed_ns, candidate) || !desiredIsValid(candidate)) {
    return false;
  }
  view_.desired = candidate;
  stop_elapsed_ns_ = elapsed_ns;
  view_.execution_time_ns = execution_ns;
  if (stop_trajectory_.state() == StopTrajectoryState::kHolding) {
    view_.session_state = SessionState::kHolding;
  }
  return true;
}

bool RollingExecution::advanceTrajectory(std::int64_t period_ns, bool final) noexcept
{
  std::uint64_t next_ns = 0U;
  if (!addTime(view_.execution_time_ns, static_cast<std::uint64_t>(period_ns), next_ns)) {
    return false;
  }
  const bool completed = final && next_ns >= view_.buffered_until_ns;
  if (completed) {
    next_ns = view_.buffered_until_ns;
  }
  JointPoint candidate;
  if (!sample(*active_trajectory_, next_ns, sampling_cursor_, candidate)) {
    return false;
  }
  view_.desired = candidate;
  view_.execution_time_ns = next_ns;
  if (completed) {
    if (view_.stop_reason == StopReason::kNone) {
      view_.stop_reason = StopReason::kCompleted;
    }
    view_.session_state = SessionState::kHolding;
    return true;
  }
  return updateReplaceableBoundary();
}

bool RollingExecution::sample(
  const TrajectoryImage & image, std::uint64_t time_ns, MonotonicTrajectoryCursor & cursor,
  JointPoint & point) noexcept
{
  const bool sampled = source_.sample != nullptr
                         ? source_.sample(source_.context, image, time_ns, cursor, point)
                         : sampleTrajectoryImageMonotonic(image, time_ns, cursor, point);
  return sampled && point.time_ns == time_ns && desiredIsValid(point);
}

bool RollingExecution::updateReplaceableBoundary() noexcept
{
  return addTime(
    view_.execution_time_ns, configuration_.replace_lead_ns, view_.replaceable_from_ns);
}

void RollingExecution::storeLiveProgress() noexcept
{
  live_execution_ns_.store(view_.execution_time_ns, std::memory_order_release);
  live_generation_.store(view_.active_generation, std::memory_order_release);
  live_replaceable_ns_.store(view_.replaceable_from_ns, std::memory_order_release);
  live_stop_reason_.store(view_.stop_reason, std::memory_order_release);
  live_state_.store(view_.session_state, std::memory_order_release);
  live_epoch_.store(view_.session_epoch, std::memory_order_release);
}

void RollingExecution::publishState(std::uint64_t steady_now_ns) noexcept
{
  auto & published = state_exchange_.writingSlot();
  published = view_;
  published.desired.time_ns = published.execution_time_ns;
  published.published_at_ns = steady_now_ns;
  state_exchange_.publish();
}

const RollingExecutionView & RollingExecution::readPublishedState() noexcept
{
  if (const auto * latest = state_exchange_.acquire()) {
    confirmed_view_ = *latest;
  }
  return confirmed_view_;
}

bool RollingExecution::readAdmissionContext(
  std::uint64_t steady_now_ns, AdmissionContext & context, const char ** failure) noexcept
{
  context = AdmissionContext{};
  const auto fail = [failure](const char * reason) {
    if (failure != nullptr) {
      *failure = reason;
    }
    return false;
  };
  if (failure != nullptr) {
    *failure = "none";
  }
  if (!active_.load(std::memory_order_acquire)) {
    return fail("inactive");
  }
  const auto epoch = live_epoch_.load(std::memory_order_acquire);
  const auto state = live_state_.load(std::memory_order_acquire);
  if (state == SessionState::kPriming && live_generation_.load(std::memory_order_acquire) == 0U) {
    context.priming = true;
    return epoch == live_epoch_.load(std::memory_order_acquire) || fail("epoch_changed");
  }
  const auto & published = readPublishedState();
  if (published.session_epoch != epoch) {
    return fail("epoch_changed");
  }
  if (published.session_state != SessionState::kRunning || state != SessionState::kRunning) {
    return fail("state_not_running");
  }
  if (elapsedExceeds(steady_now_ns, published.published_at_ns, configuration_.maximum_period_ns)) {
    return fail("snapshot_stale");
  }
  std::uint64_t stop_duration_ns = 0U;
  if (!stopDuration(published.desired, stop_duration_ns)) {
    return fail("invalid_desired");
  }
  context.execution_time_ns =
    std::max(published.execution_time_ns, live_execution_ns_.load(std::memory_order_acquire));
  // The production envelope uses the same acceleration for motion and braking, hence a ratio
  // of one. Keep the proof conservative if another validated envelope supplies weaker braking.
  const long double growth_ns = std::ceil(
    static_cast<long double>(context.execution_time_ns - published.execution_time_ns) *
    stop_time_growth_ratio_);
  if (
    !std::isfinite(growth_ns) ||
    growth_ns > static_cast<long double>(std::numeric_limits<std::uint64_t>::max()) ||
    !addTime(stop_duration_ns, static_cast<std::uint64_t>(growth_ns), stop_duration_ns)) {
    return fail("time_overflow");
  }
  const auto & guard = configuration_.scheduling_guard;
  if (
    !addTime(stop_duration_ns, guard.one_cycle_detection_ns, stop_duration_ns) ||
    !addTime(stop_duration_ns, guard.stop_time_growth_ns, stop_duration_ns) ||
    !addTime(stop_duration_ns, guard.non_rt_to_rt_visibility_ns, stop_duration_ns) ||
    !addTime(stop_duration_ns, guard.period_quantization_ns, stop_duration_ns)) {
    return fail("time_overflow");
  }
  context.minimum_horizon_ns = stop_duration_ns;
  context.replaceable_from_ns =
    std::max(published.replaceable_from_ns, live_replaceable_ns_.load(std::memory_order_acquire));
  context.active_generation =
    std::max(published.active_generation, live_generation_.load(std::memory_order_acquire));
  if (live_state_.load(std::memory_order_acquire) != SessionState::kRunning) {
    return fail("state_not_running");
  }
  return epoch == live_epoch_.load(std::memory_order_acquire) || fail("epoch_changed");
}

bool RollingExecution::desiredIsValid(const JointPoint & point) const noexcept
{
  for (std::size_t index = 0U; index < kAxisCount; ++index) {
    const auto & axis = envelope_.axes[index];
    if (
      !std::isfinite(point.positions[index]) || !std::isfinite(point.velocities[index]) ||
      point.positions[index] < axis.position_lower + axis.position_margin_lower ||
      point.positions[index] > axis.position_upper - axis.position_margin_upper ||
      point.velocities[index] > axis.velocity_positive ||
      point.velocities[index] < -axis.velocity_negative) {
      return false;
    }
  }
  return true;
}

bool RollingExecution::stopDuration(
  const JointPoint & point, std::uint64_t & duration_ns) const noexcept
{
  if (!desiredIsValid(point)) {
    return false;
  }
  long double seconds = 0.0L;
  for (std::size_t index = 0U; index < kAxisCount; ++index) {
    const double velocity = point.velocities[index];
    const auto & axis = envelope_.axes[index];
    const double acceleration =
      velocity >= 0.0 ? axis.stop_acceleration_positive : axis.stop_acceleration_negative;
    seconds = std::max(
      seconds, static_cast<long double>(stoppingDurationSeconds(std::abs(velocity), acceleration)));
  }
  double conservative_seconds = 0.0;
  if (!conservativeStopDuration(static_cast<double>(seconds), conservative_seconds)) return false;
  const long double nanoseconds =
    std::ceil(static_cast<long double>(conservative_seconds) * 1.0e9L);
  if (
    !std::isfinite(nanoseconds) || nanoseconds < 0.0L ||
    nanoseconds > static_cast<long double>(std::numeric_limits<std::uint64_t>::max())) {
    return false;
  }
  duration_ns = static_cast<std::uint64_t>(nanoseconds);
  return true;
}

bool RollingExecution::validPeriod(std::int64_t period_ns) const noexcept
{
  return period_ns > 0 && static_cast<std::uint64_t>(period_ns) <= configuration_.maximum_period_ns;
}

bool RollingExecution::addTime(
  std::uint64_t value, std::uint64_t increment, std::uint64_t & sum) noexcept
{
  if (increment > std::numeric_limits<std::uint64_t>::max() - value) {
    return false;
  }
  sum = value + increment;
  return true;
}

bool RollingExecution::elapsedExceeds(
  std::uint64_t now, std::uint64_t start, std::uint64_t limit) noexcept
{
  return now < start || now - start > limit;
}

}  // namespace ctrl_rolling_trajectory
