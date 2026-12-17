#include "ctrl_swerve/chassis_trajectory_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ctrl_swerve
{
namespace
{
bool within_output_limits(const coordinated::Sample & sample,
  const coordinated::Geometry & geometry, const coordinated::Limits & limits) noexcept
{
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & angle = geometry.steering[i];
    if (!(sample.steering_angle[i] >= angle.minimum_rad + angle.margin_rad &&
      sample.steering_angle[i] <= angle.maximum_rad - angle.margin_rad) ||
      !std::isfinite(sample.wheel_speed[i]) ||
      std::abs(sample.wheel_speed[i]) > limits.modules[i].wheel_speed)
    {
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
  std::uint64_t epoch, const std::array<double, kSwerveModuleCount> & angles) noexcept
{
  // Both users are quiescent; retire any old publication and any unread state.
  (void)images_.acquire();
  (void)states_.acquire();
  stop_request_.store(0U);
  view_ = {};
  view_.progress.epoch = epoch == 0U ? 1U : epoch;
  view_.reference.steering_angle = angles;
  has_active_ = have_time_ = false;
  active_slot_ = 0U;
  pending_slot_ = 1U;
  stop_ = {};
  if (epoch == 0U || !coordinated::valid_limits(limits_) ||
    !std::isfinite(handoff_margin_s_) || handoff_margin_s_ < 0.0 ||
    !std::all_of(angles.begin(), angles.end(), [](double angle) {return std::isfinite(angle);}))
  {
    fault(ChassisTrajectoryReason::invariant);
  }
  publish_state(0);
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
  if (view_.progress.state == ChassisTrajectoryState::fault) {return;}
  if (view_.progress.epoch != std::numeric_limits<std::uint64_t>::max()) {
    ++view_.progress.epoch;
  }
  view_.progress.state = ChassisTrajectoryState::fault;
  if (view_.progress.has_pending) {view_.candidate_rejection = reason;}
  view_.progress.has_pending = false;
  view_.pending_sequence = 0U;
  view_.pending_start_ros_ns = 0;
  view_.stop_reason = reason;
  view_.reference_valid = false;
}

void ChassisTrajectoryExecutor::begin_stop(
  ChassisTrajectoryReason reason, std::int64_t steady_now_ns) noexcept
{
  if (view_.progress.state == ChassisTrajectoryState::stopping ||
    view_.progress.state == ChassisTrajectoryState::fault)
  {
    return;
  }
  if (view_.progress.epoch == std::numeric_limits<std::uint64_t>::max()) {
    fault(ChassisTrajectoryReason::invariant);
    return;
  }
  if (has_active_) {
    const auto result = coordinated::begin_path_stop(owned_[active_slot_], view_.phase_s, limits_);
    if (!result) {
      fault(ChassisTrajectoryReason::stop_reserve);
      return;
    }
    stop_ = *result;
  }
  ++view_.progress.epoch;
  if (view_.progress.has_pending) {view_.candidate_rejection = reason;}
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

void ChassisTrajectoryExecutor::receive_image(std::int64_t ros_now_ns) noexcept
{
  const auto * image = images_.acquire();
  if (!image) {return;}
  view_.observed_epoch = image->epoch;
  view_.observed_sequence = image->pending_sequence;
  view_.receipt_generation = image->generation;
  view_.observed_activated = false;
  view_.candidate_rejection = ChassisTrajectoryReason::none;
  // A canceled epoch may still be queued or be published after the RT STOP fence.
  // Retire it before comparing its formerly-active identity with the current one.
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
  if (image->has_active != has_active_ ||
    image->active_sequence != view_.progress.active_sequence ||
    (has_active_ && image->active_start_ros_ns != view_.active_start_ros_ns))
  {
    view_.candidate_rejection = ChassisTrajectoryReason::invariant;
    fault(ChassisTrajectoryReason::invariant);
    return;
  }
  if (!image->has_pending) {return;}
  if (view_.progress.state != ChassisTrajectoryState::track &&
    view_.progress.state != ChassisTrajectoryState::holding)
  {
    view_.candidate_rejection = ChassisTrajectoryReason::not_ready;
  } else if (view_.progress.has_pending) {
    view_.candidate_rejection = ChassisTrajectoryReason::busy;
  } else if (image->pending_start_ros_ns <= ros_now_ns) {
    view_.candidate_rejection = ChassisTrajectoryReason::late;
  } else if (image->pending_sequence == 0U) {
    fault(ChassisTrajectoryReason::invariant);
  } else {
    // The only full trajectory copy on the RT path. Never retain image pointers.
    owned_[pending_slot_] = image->pending;
    view_.progress.has_pending = true;
    view_.pending_sequence = image->pending_sequence;
    view_.pending_start_ros_ns = image->pending_start_ros_ns;
  }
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
  progress_revision_.fetch_add(1U);
  states_.writingSlot() = view_;
  states_.publish();
}

bool ChassisTrajectoryExecutor::read_progress(ChassisTrajectoryProgress & progress) const noexcept
{
  const auto before = progress_revision_.load();
  if ((before & 1U) != 0U) {return false;}
  ChassisTrajectoryProgress result{epoch_.load(), state_.load(), active_sequence_.load(),
    has_pending_.load()};
  if (before != progress_revision_.load()) {return false;}
  progress = result;
  return true;
}

coordinated::Phase ChassisTrajectoryExecutor::phase() const noexcept
{
  if (view_.progress.state == ChassisTrajectoryState::stopping) {
    return braking_phase_;
  }
  return {view_.phase_s, view_.progress.state == ChassisTrajectoryState::track ? 1.0 : 0.0, 0.0, 0.0};
}

double ChassisTrajectoryExecutor::track_remaining_s() const noexcept
{
  return view_.progress.state == ChassisTrajectoryState::track ?
    std::max(0.0, owned_[active_slot_].track_end_s - view_.phase_s) : 0.0;
}

const ChassisTrajectoryStateView & ChassisTrajectoryExecutor::step(
  std::int64_t ros_now_ns, std::int64_t steady_now_ns, bool healthy, bool clock_valid) noexcept
{
  if (!healthy) {
    fault(ChassisTrajectoryReason::unhealthy);
  } else if (ros_now_ns < 0 || steady_now_ns < 0 ||
    (have_time_ && (ros_now_ns < previous_ros_ns_ || steady_now_ns < previous_steady_ns_)))
  {
    fault(ChassisTrajectoryReason::time_backwards);
  }
  have_time_ = true;
  previous_ros_ns_ = ros_now_ns;
  previous_steady_ns_ = steady_now_ns;
  if (view_.progress.state == ChassisTrajectoryState::track && clock_valid) {
    view_.phase_s = static_cast<double>(ros_now_ns - view_.active_start_ros_ns) * 1e-9;
  }
  const auto stop_epoch = stop_request_.exchange(0U, std::memory_order_acq_rel);
  if (stop_epoch != 0U && stop_epoch == view_.progress.epoch) {
    begin_stop(ChassisTrajectoryReason::stop, steady_now_ns);
  }
  if (!clock_valid && (view_.progress.state == ChassisTrajectoryState::track ||
    view_.progress.has_pending))
  {
    // Keep the last trustworthy phase when ROS jumped; STOP uses steady time.
    begin_stop(ChassisTrajectoryReason::clock, steady_now_ns);
  }
  receive_image(ros_now_ns);
  // A candidate can have arrived in this step after the clock check above.
  if (!clock_valid && view_.progress.has_pending) {
    begin_stop(ChassisTrajectoryReason::clock, steady_now_ns);
  }
  const bool due = view_.progress.has_pending && ros_now_ns >= view_.pending_start_ros_ns &&
    (view_.progress.state == ChassisTrajectoryState::track ||
    view_.progress.state == ChassisTrajectoryState::holding);
  bool checked_handoff = false;
  if (due && has_active_) {
    // Admission checked the scheduled seam. A late tick must prove the actual
    // handoff phase before giving up the old image and its remaining geometry.
    const auto & candidate = owned_[pending_slot_];
    const double offset = static_cast<double>(ros_now_ns - view_.pending_start_ros_ns) * 1e-9;
    const double preview = std::min(candidate.track_end_s, offset + handoff_margin_s_);
    checked_handoff = offset < candidate.track_end_s &&
      coordinated::begin_path_stop(candidate, offset, limits_) &&
      coordinated::begin_path_stop(candidate, preview, limits_);
    if (!checked_handoff) {
      view_.candidate_rejection = ChassisTrajectoryReason::stop_reserve;
      view_.progress.has_pending = false;
      view_.pending_sequence = 0U;
      view_.pending_start_ros_ns = 0;
    }
  }
  if (due && view_.progress.has_pending) {
    std::swap(active_slot_, pending_slot_);
    has_active_ = true;
    view_.active_epoch = view_.progress.epoch;
    view_.observed_activated = view_.observed_epoch == view_.active_epoch &&
      view_.observed_sequence == view_.pending_sequence;
    view_.progress.active_sequence = view_.pending_sequence;
    view_.active_start_ros_ns = view_.pending_start_ros_ns;
    view_.progress.has_pending = false;
    view_.pending_sequence = 0U;
    view_.pending_start_ros_ns = 0;
    view_.progress.state = ChassisTrajectoryState::track;
    view_.stop_reason = ChassisTrajectoryReason::none;
    view_.stop_duration_s = view_.stop_elapsed_s = 0.0;
  }
  if (view_.progress.state == ChassisTrajectoryState::track) {
    view_.phase_s = static_cast<double>(ros_now_ns - view_.active_start_ros_ns) * 1e-9;
    const auto & active = owned_[active_slot_];
    const double preview = view_.phase_s + handoff_margin_s_;
    if (preview >= active.track_end_s) {
      begin_stop(ChassisTrajectoryReason::track_end, steady_now_ns);
    } else if (!coordinated::sample_trajectory(active, coordinated::Phase{view_.phase_s},
      view_.reference))
    {
      fault(ChassisTrajectoryReason::sample_invalid);
    } else {
      view_.reference_valid = true;
      std::size_t index = 0U;
      if (!coordinated::trajectory_segment_index(active, view_.phase_s, index)) {
        fault(ChassisTrajectoryReason::sample_invalid);
      } else if (!coordinated::sample_within_bounds(
          view_.reference, active.segments[index].envelope) ||
        !within_output_limits(view_.reference, active.segments[index].geometry, limits_))
      {
        begin_stop(ChassisTrajectoryReason::envelope_mismatch, steady_now_ns);
      } else if (!checked_handoff && (!coordinated::begin_path_stop(active, view_.phase_s, limits_) ||
        !coordinated::begin_path_stop(active, preview, limits_)))
      {
        begin_stop(ChassisTrajectoryReason::stop_reserve, steady_now_ns);
      }
    }
  }
  if (view_.progress.state == ChassisTrajectoryState::stopping) {
    view_.stop_elapsed_s = static_cast<double>(steady_now_ns - stop_start_steady_ns_) * 1e-9;
    if (!coordinated::sample_path_stop(owned_[active_slot_], stop_, view_.stop_elapsed_s,
      limits_, view_.reference, braking_phase_))
    {
      fault(ChassisTrajectoryReason::sample_invalid);
    } else if (!within_output_limits(
        view_.reference, owned_[active_slot_].segments[0].geometry, limits_))
    {
      fault(ChassisTrajectoryReason::envelope_mismatch);
    } else {
      view_.phase_s = braking_phase_.position_s;
      view_.reference_valid = true;
      if (view_.stop_elapsed_s >= stop_.duration_s) {hold();}
    }
  }
  publish_state(steady_now_ns);
  return view_;
}
}  // namespace ctrl_swerve
