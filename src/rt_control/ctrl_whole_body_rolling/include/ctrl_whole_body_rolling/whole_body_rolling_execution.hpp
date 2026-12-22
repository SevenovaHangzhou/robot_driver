#ifndef CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_EXECUTION_HPP_
#define CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_EXECUTION_HPP_

#include <optional>

#include "ctrl_rolling_trajectory/upper_rolling_engine.hpp"
#include "ctrl_whole_body_rolling/swerve_rolling_engine.hpp"
#include "ctrl_whole_body_rolling/whole_body_rolling_coordinator.hpp"

namespace ctrl_whole_body_rolling
{

struct WholeBodyExecutionConfiguration
{
  ctrl_rolling_trajectory::UpperEngineConfiguration upper{};
  ctrl_rolling_trajectory::DynamicEnvelope upper_envelope{};
  ctrl_swerve::coordinated::Limits base_limits{};
  double base_handoff_margin_s{0.002};
};

struct WholeBodyTerminal
{
  std::uint64_t generation{}, epoch{}, revision{};
  WholeBodyOutcome outcome{WholeBodyOutcome::none};
  StopSide first_stop_side{StopSide::none};
};

struct WholeBodyExecutionStatus
{
  WholeBodyTerminal terminal{};
  ctrl_rolling_trajectory::UpperEngineStatus upper{};
  SwerveEngineStatus base{};
  WholeBodyOutcome outcome{WholeBodyOutcome::none};
  StopSide first_stop_side{StopSide::none};
  std::uint64_t timeline_revision{0U}, epoch{0U};
  bool upper_final{}, base_final{}, combined{};
};

class WholeBodyRollingExecution final
{
public:
  bool configure(const WholeBodyExecutionConfiguration & configuration);
  bool reset(
    const ActivationSession & activation_session, std::uint64_t generation, std::uint64_t epoch,
    const ctrl_rolling_trajectory::JointPoint & upper_anchor, std::uint64_t base_epoch,
    const std::array<double, ctrl_swerve::kSwerveModuleCount> & base_angles,
    std::uint64_t base_steady_now_ns = 0U) noexcept;

  InstallResult install(
    const WholeBodyCandidate & candidate,
    const ctrl_rolling_trajectory::TrajectoryImage * upper_image,
    const ctrl_swerve::ChassisTrajectoryImage * base_image, std::uint64_t now_ns = 0U) noexcept;
  void cancel(std::uint64_t now, bool combined, std::uint64_t grant_generation) noexcept;
  void stop(std::uint64_t now, StopSide side, WholeBodyOutcome outcome) noexcept;

  bool step(const WholeBodyTimeFrame & time, bool upper_healthy, bool base_healthy) noexcept;

  [[nodiscard]] const WholeBodyExecutionStatus & status() const noexcept { return status_; }
  [[nodiscard]] ctrl_rolling_trajectory::UpperRollingEngine & upper() noexcept { return upper_; }

  [[nodiscard]] SwerveRollingEngine & base() noexcept { return *base_; }

private:
  static EngineStatus to_engine_status(
    const ctrl_rolling_trajectory::UpperEngineStatus & status) noexcept;
  static EngineStatus to_engine_status(const SwerveEngineStatus & status) noexcept;

  WholeBodyRollingCoordinator coordinator_{};
  ctrl_rolling_trajectory::UpperRollingEngine upper_{};
  std::optional<SwerveRollingEngine> base_{};
  WholeBodyExecutionStatus status_{};
  WholeBodyTerminal ending_{};
  std::uint64_t grant_generation_{};
  void finish_if_stopped() noexcept;
  bool configured_{false};
};

}  // namespace ctrl_whole_body_rolling

#endif  // CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_EXECUTION_HPP_
