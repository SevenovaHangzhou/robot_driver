#ifndef CTRL_WHOLE_BODY_ROLLING__SWERVE_ROLLING_ENGINE_HPP_
#define CTRL_WHOLE_BODY_ROLLING__SWERVE_ROLLING_ENGINE_HPP_

#include <array>
#include <cstdint>

#include "ctrl_swerve/chassis_trajectory_executor.hpp"

namespace ctrl_whole_body_rolling
{

struct SwerveEngineTime
{
  std::uint64_t steady_now_ns{0U};
  bool healthy{false};
};

struct SwerveEngineStatus
{
  ctrl_swerve::ChassisTrajectoryState phase{ctrl_swerve::ChassisTrajectoryState::holding};
  ctrl_swerve::ChassisTrajectoryReason stop_reason{ctrl_swerve::ChassisTrajectoryReason::none};
  std::uint64_t active_sequence{0U};
  std::uint64_t timeline_revision{0U};
  bool reference_valid{false};
  bool planned_completion{false};
  bool protection_stop{false};
  bool fault{false};
};

class SwerveRollingEngine final
{
public:
  SwerveRollingEngine(
    const ctrl_swerve::coordinated::Limits & limits, double handoff_margin_s) noexcept;

  void reset(
    std::uint64_t epoch, const std::array<double, ctrl_swerve::kSwerveModuleCount> & angles,
    std::uint64_t steady_now_ns = 0U) noexcept;
  bool try_install(const ctrl_swerve::ChassisTrajectoryImage & image, std::int64_t now) noexcept
  {
    return executor_.try_install(image, now);
  }
  bool install(const ctrl_swerve::ChassisTrajectoryImage & image) noexcept
  {
    return try_install(image, executor_.state().published_at_steady_ns);
  }
  void stop_now(std::int64_t now) noexcept { executor_.stop_now(now); }
  void request_stop() noexcept;
  bool step(const SwerveEngineTime & time) noexcept;

  [[nodiscard]] ctrl_swerve::ChassisTrajectoryExecutor & executor() noexcept { return executor_; }
  [[nodiscard]] const ctrl_swerve::ChassisTrajectoryStateView & state() const noexcept
  {
    return executor_.state();
  }
  [[nodiscard]] SwerveEngineStatus status() const noexcept;

private:
  ctrl_swerve::ChassisTrajectoryExecutor executor_;
};

}  // namespace ctrl_whole_body_rolling

#endif  // CTRL_WHOLE_BODY_ROLLING__SWERVE_ROLLING_ENGINE_HPP_
