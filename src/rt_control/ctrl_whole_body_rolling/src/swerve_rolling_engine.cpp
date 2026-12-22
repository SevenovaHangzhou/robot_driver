#include "ctrl_whole_body_rolling/swerve_rolling_engine.hpp"

#include <limits>

namespace ctrl_whole_body_rolling
{

SwerveRollingEngine::SwerveRollingEngine(
  const ctrl_swerve::coordinated::Limits & limits, double handoff_margin_s) noexcept
: executor_(limits, handoff_margin_s)
{
}

void SwerveRollingEngine::reset(
  std::uint64_t epoch, const std::array<double, ctrl_swerve::kSwerveModuleCount> & angles,
  std::uint64_t steady_now_ns) noexcept
{
  const auto steady_ns =
    steady_now_ns <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())
      ? static_cast<std::int64_t>(steady_now_ns)
      : 0;
  executor_.reset(epoch, angles, steady_ns);
}

void SwerveRollingEngine::request_stop() noexcept
{
  ctrl_swerve::ChassisTrajectoryProgress progress{};
  if (executor_.read_progress(progress)) {
    executor_.request_stop(progress.epoch);
  }
}

bool SwerveRollingEngine::step(const SwerveEngineTime & time) noexcept
{
  if (time.steady_now_ns > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
    return false;
  }
  return executor_.step(static_cast<std::int64_t>(time.steady_now_ns), time.healthy)
           .progress.state != ctrl_swerve::ChassisTrajectoryState::fault;
}

SwerveEngineStatus SwerveRollingEngine::status() const noexcept
{
  SwerveEngineStatus result{};
  const auto & view = state();
  result.phase = view.progress.state;
  result.stop_reason = view.stop_reason;
  result.active_sequence = view.progress.active_sequence;
  result.timeline_revision = view.progress.timeline_revision;
  result.reference_valid = view.reference_valid;
  result.planned_completion = view.stop_reason == ctrl_swerve::ChassisTrajectoryReason::track_end;
  result.fault = view.progress.state == ctrl_swerve::ChassisTrajectoryState::fault;
  result.protection_stop = !result.fault && !result.planned_completion &&
                           view.stop_reason != ctrl_swerve::ChassisTrajectoryReason::none;
  return result;
}

}  // namespace ctrl_whole_body_rolling
