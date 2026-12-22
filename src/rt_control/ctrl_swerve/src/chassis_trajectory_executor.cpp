#include "ctrl_swerve/chassis_trajectory_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ctrl_swerve
{
namespace
{
bool within_output_limits(
  const coordinated::Sample & sample, const coordinated::Geometry & geometry,
  const coordinated::Limits & limits) noexcept
{
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & angle = geometry.steering[i];
    if (
      !(sample.steering_angle[i] >= angle.minimum_rad + angle.margin_rad &&
        sample.steering_angle[i] <= angle.maximum_rad - angle.margin_rad) ||
      !std::isfinite(sample.wheel_speed[i]) ||
      std::abs(sample.wheel_speed[i]) > limits.modules[i].wheel_speed) {
      return false;
    }
  }
  return true;
}
}  // namespace

ChassisTrajectoryExecutor::ChassisTrajectoryExecutor(
  const coordinated::Limits & limits, double handoff_margin_s) noexcept
: limits_(limits), handoff_margin_s_(handoff_margin_s)
{
  reset(1U, {});
}

void ChassisTrajectoryExecutor::reset(
  std::uint64_t epoch, const std::array<double, kSwerveModuleCount> & angles,
  std::int64_t steady_now_ns) noexcept
{
  // Both users are quiescent; retire any old publication and any unread state.
  (void)images_.acquire();
  (void)states_.acquire();
  stop_request_.store(0U);
  view_ = {};
  view_.progress.epoch = epoch == 0U ? 1U : epoch;
  view_.reference.steering_angle = angles;
  has_active_ = have_time_ = has_clock_anchor_ = false;
  previous_steady_ns_ = 0;
  clock_anchor_ros_ns_ = clock_anchor_steady_ns_ = 0;
  installed_.path.count = 0;
  stop_ = {};
  if (
    epoch == 0U || !coordinated::valid_limits(limits_) || !std::isfinite(handoff_margin_s_) ||
    handoff_margin_s_ < 0.0 ||
    !std::all_of(angles.begin(), angles.end(), [](double angle) { return std::isfinite(angle); })) {
    fault(ChassisTrajectoryReason::invariant);
  }
  publish_state(steady_now_ns);
}

void ChassisTrajectoryExecutor::hold() noexcept
{
  const auto angles = view_.reference.steering_angle;
  view_.reference = {};
  view_.reference.steering_angle = angles;
  view_.reference_valid = true;
  view_.progress.state = ChassisTrajectoryState::holding;
  view_.progress.active_sequence = 0U;
  view_.active_epoch = 0U;
  view_.active_start_ros_ns = 0;
  has_active_ = false;
}

void ChassisTrajectoryExecutor::fault(ChassisTrajectoryReason reason) noexcept
{
  if (view_.progress.state == ChassisTrajectoryState::fault) {
    return;
  }
  if (view_.progress.epoch != std::numeric_limits<std::uint64_t>::max()) {
    ++view_.progress.epoch;
  }
  view_.progress.state = ChassisTrajectoryState::fault;
  view_.progress.timeline_revision = 0;
  if (view_.progress.has_pending) {
    view_.candidate_rejection = reason;
  }
  view_.progress.has_pending = false;
  view_.pending_sequence = 0U;
  view_.pending_start_ros_ns = 0;
  view_.stop_reason = reason;
  view_.reference_valid = false;
}

void ChassisTrajectoryExecutor::begin_stop(
  ChassisTrajectoryReason reason, std::int64_t steady_now_ns) noexcept
{
  if (
    view_.progress.state == ChassisTrajectoryState::stopping ||
    view_.progress.state == ChassisTrajectoryState::fault) {
    return;
  }
  if (view_.progress.epoch == std::numeric_limits<std::uint64_t>::max()) {
    fault(ChassisTrajectoryReason::invariant);
    return;
  }
  if (has_active_) {
    const auto result = coordinated::begin_path_stop(installed_.path, view_.phase_s, limits_);
    if (!result) {
      fault(ChassisTrajectoryReason::stop_reserve);
      return;
    }
    stop_ = *result;
  }
  has_clock_anchor_ = false;
  clock_anchor_ros_ns_ = clock_anchor_steady_ns_ = 0;
  ++view_.progress.epoch;
  view_.progress.timeline_revision = 0;
  if (view_.progress.has_pending) {
    view_.candidate_rejection = reason;
  }
  view_.progress.has_pending = false;
  view_.pending_sequence = 0U;
  view_.pending_start_ros_ns = 0;
  view_.stop_reason = reason;
  view_.stop_elapsed_s = 0.0;
  if (!has_active_) {
    view_.stop_duration_s = 0.0;
    hold();
    return;
  }
  stop_start_steady_ns_ = steady_now_ns;
  view_.stop_duration_s = stop_.duration_s;
  view_.progress.state = ChassisTrajectoryState::stopping;
}

bool ChassisTrajectoryExecutor::try_install(
  const ChassisTrajectoryImage & candidate, std::int64_t steady_now_ns) noexcept
{
  if (
    steady_now_ns < 0 || (have_time_ && steady_now_ns < previous_steady_ns_) ||
    stop_request_.load(std::memory_order_acquire) == view_.progress.epoch) {
    return false;
  }
  receive_image(&candidate, steady_now_ns);
  return view_.observed_installed;
}

const ChassisTrajectoryStateView & ChassisTrajectoryExecutor::stop_now(
  std::int64_t steady_now_ns) noexcept
{
  begin_stop(ChassisTrajectoryReason::stop, steady_now_ns);
  publish_state(steady_now_ns);
  return view_;
}

void ChassisTrajectoryExecutor::receive_image(
  const ChassisTrajectoryImage * image, std::int64_t steady_now_ns) noexcept
{
  view_.observed_epoch = image->epoch;
  view_.observed_sequence = image->sequence;
  view_.receipt_generation = image->generation;
  view_.observed_installed = false;
  view_.candidate_rejection = ChassisTrajectoryReason::none;
  // A canceled epoch may still be queued or be published after the RT STOP fence.
  if (image->epoch != view_.progress.epoch) {
    view_.candidate_rejection = ChassisTrajectoryReason::stale_epoch;
    view_.observed_generation = std::max(view_.observed_generation, image->generation);
    return;
  }
  if (image->generation <= view_.observed_generation) {
    view_.candidate_rejection = ChassisTrajectoryReason::stale_generation;
    return;
  }
  view_.observed_generation = image->generation;
  const auto & next = image->timeline;
  const auto & path = next.path;
  std::int64_t plan_now_ns = 0;
  const bool anchor_matches =
    !has_clock_anchor_ || (image->clock_anchor_ros_ns == clock_anchor_ros_ns_ &&
                           image->clock_anchor_steady_ns == clock_anchor_steady_ns_);
  if (
    view_.progress.state != ChassisTrajectoryState::track &&
    view_.progress.state != ChassisTrajectoryState::holding) {
    view_.candidate_rejection = ChassisTrajectoryReason::not_ready;
  } else if (
    !anchor_matches ||
    !plan_time_from_steady(
      image->clock_anchor_ros_ns, image->clock_anchor_steady_ns, steady_now_ns, plan_now_ns)) {
    view_.candidate_rejection = ChassisTrajectoryReason::clock;
  } else if (image->base_revision != view_.progress.timeline_revision) {
    view_.candidate_rejection = ChassisTrajectoryReason::base_changed;
  } else if (image->replace_from_ns <= plan_now_ns) {
    view_.candidate_rejection = ChassisTrajectoryReason::late;
  } else if (
    image->sequence <= image->base_revision || !path.count ||
    path.count > coordinated::kImageSegments ||
    next.owners[path.count - 1].sequence != image->sequence ||
    next.owners[path.count - 1].start_ns != image->replace_from_ns) {
    view_.candidate_rejection = ChassisTrajectoryReason::invariant;
  } else {
    // Joining a new suffix changes the geometry of a stop starting *before* T.
    // Keep the old image until both the current and preview states are viable.
    const double now = std::max(0., next.phase(plan_now_ns));
    const double preview = coordinated::plan_seconds(now + handoff_margin_s_);
    if (
      image->base_revision &&
      (preview >= path.track_end_s || !coordinated::begin_path_stop(path, now, limits_) ||
       !coordinated::begin_path_stop(path, preview, limits_))) {
      view_.candidate_rejection = ChassisTrajectoryReason::stop_reserve;
      return;
    }
    installed_ = next;
    clock_anchor_ros_ns_ = image->clock_anchor_ros_ns;
    clock_anchor_steady_ns_ = image->clock_anchor_steady_ns;
    has_clock_anchor_ = true;
    view_.progress.timeline_revision = image->sequence;
    // A new installed path may wait in HOLDING until its start. The previous stop no
    // longer describes this path, even before advance_timeline selects its first owner.
    view_.stop_reason = ChassisTrajectoryReason::none;
    view_.observed_installed = true;
  }
}

void ChassisTrajectoryExecutor::advance_timeline(std::int64_t now) noexcept
{
  if (!view_.progress.timeline_revision) {
    return;
  }
  const auto & owners = installed_.owners;
  std::size_t next = 0;
  while (next < installed_.path.count && owners[next].start_ns <= now) {
    ++next;
  }
  view_.progress.has_pending = next < installed_.path.count;
  view_.pending_sequence = view_.progress.has_pending ? owners[next].sequence : 0;
  view_.pending_start_ros_ns = view_.progress.has_pending ? owners[next].start_ns : 0;
  if (!next) {
    return;
  }
  has_active_ = true;
  view_.active_epoch = view_.progress.epoch;
  view_.progress.active_sequence = owners[next - 1].sequence;
  view_.active_start_ros_ns = owners[next - 1].start_ns;
  view_.progress.state = ChassisTrajectoryState::track;
  view_.stop_reason = ChassisTrajectoryReason::none;
  view_.stop_duration_s = view_.stop_elapsed_s = 0.;
  view_.phase_s = installed_.phase(now);
}

void ChassisTrajectoryExecutor::publish_state(std::int64_t steady_now_ns) noexcept
{
  view_.published_at_steady_ns = steady_now_ns;
  // All participating atomics are sequentially consistent. A reader accepts only
  // an unchanged even revision, avoiding a torn combination without a retry loop.
  progress_revision_.fetch_add(1U);
  epoch_.store(view_.progress.epoch);
  state_.store(view_.progress.state);
  active_sequence_.store(view_.progress.active_sequence);
  has_pending_.store(view_.progress.has_pending);
  timeline_revision_.store(view_.progress.timeline_revision);
  progress_revision_.fetch_add(1U);
  states_.writingSlot() = view_;
  states_.publish();
}

bool ChassisTrajectoryExecutor::read_progress(ChassisTrajectoryProgress & progress) const noexcept
{
  const auto before = progress_revision_.load();
  if ((before & 1U) != 0U) {
    return false;
  }
  ChassisTrajectoryProgress result{
    epoch_.load(), state_.load(), active_sequence_.load(), has_pending_.load(),
    timeline_revision_.load()};
  if (before != progress_revision_.load()) {
    return false;
  }
  progress = result;
  return true;
}

coordinated::Phase ChassisTrajectoryExecutor::phase() const noexcept
{
  if (!has_active_) {
    return {0., 0., 0., 0.};
  }
  auto value = view_.progress.state == ChassisTrajectoryState::stopping
                 ? braking_phase_
                 : coordinated::Phase{view_.phase_s};
  value.position_s -= installed_.phase(view_.active_start_ros_ns);
  return value;
}

double ChassisTrajectoryExecutor::track_remaining_s() const noexcept
{
  return view_.progress.state == ChassisTrajectoryState::track
           ? std::max(0.0, installed_.path.track_end_s - view_.phase_s)
           : 0.0;
}

const ChassisTrajectoryStateView & ChassisTrajectoryExecutor::step(
  std::int64_t steady_now_ns, bool healthy) noexcept
{
  if (!healthy) {
    fault(ChassisTrajectoryReason::unhealthy);
  } else if (steady_now_ns < 0 || (have_time_ && steady_now_ns < previous_steady_ns_)) {
    fault(ChassisTrajectoryReason::time_backwards);
  }
  have_time_ = true;
  previous_steady_ns_ = steady_now_ns;
  const auto stop_epoch = stop_request_.exchange(0U, std::memory_order_acq_rel);
  if (stop_epoch != 0U && stop_epoch == view_.progress.epoch) {
    begin_stop(ChassisTrajectoryReason::stop, steady_now_ns);
  }
  if (const auto * image = images_.acquire()) {
    receive_image(image, steady_now_ns);
  }
  std::int64_t plan_now_ns = 0;
  if (
    has_clock_anchor_ &&
    !plan_time_from_steady(
      clock_anchor_ros_ns_, clock_anchor_steady_ns_, steady_now_ns, plan_now_ns)) {
    fault(ChassisTrajectoryReason::invariant);
  }
  if (has_clock_anchor_) {
    advance_timeline(plan_now_ns);
  }
  if (view_.progress.state == ChassisTrajectoryState::track) {
    const auto & active = installed_.path;
    const double preview = coordinated::plan_seconds(view_.phase_s + handoff_margin_s_);
    if (preview >= active.track_end_s) {
      begin_stop(ChassisTrajectoryReason::track_end, steady_now_ns);
    } else if (!coordinated::sample_trajectory(
                 active, coordinated::Phase{view_.phase_s}, view_.reference)) {
      fault(ChassisTrajectoryReason::sample_invalid);
    } else {
      view_.reference_valid = true;
      std::size_t index = 0U;
      if (!coordinated::trajectory_segment_index(active, view_.phase_s, index)) {
        fault(ChassisTrajectoryReason::sample_invalid);
      } else if (
        !coordinated::sample_within_bounds(view_.reference, active.segments[index].envelope) ||
        !within_output_limits(view_.reference, active.segments[index].geometry, limits_)) {
        begin_stop(ChassisTrajectoryReason::envelope_mismatch, steady_now_ns);
      } else if (
        !coordinated::begin_path_stop(active, view_.phase_s, limits_) ||
        !coordinated::begin_path_stop(active, preview, limits_)) {
        begin_stop(ChassisTrajectoryReason::stop_reserve, steady_now_ns);
      }
    }
  }
  if (view_.progress.state == ChassisTrajectoryState::stopping) {
    view_.stop_elapsed_s = static_cast<double>(steady_now_ns - stop_start_steady_ns_) * 1e-9;
    if (!coordinated::sample_path_stop(
          installed_.path, stop_, view_.stop_elapsed_s, limits_, view_.reference, braking_phase_)) {
      fault(ChassisTrajectoryReason::sample_invalid);
    } else if (!within_output_limits(
                 view_.reference, installed_.path.segments[0].geometry, limits_)) {
      fault(ChassisTrajectoryReason::envelope_mismatch);
    } else {
      view_.phase_s = braking_phase_.position_s;
      view_.reference_valid = true;
      if (view_.stop_elapsed_s >= stop_.duration_s) {
        hold();
      }
    }
  }
  publish_state(steady_now_ns);
  return view_;
}
}  // namespace ctrl_swerve
