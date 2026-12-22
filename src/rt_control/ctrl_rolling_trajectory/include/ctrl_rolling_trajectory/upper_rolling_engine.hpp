#ifndef CTRL_ROLLING_TRAJECTORY__UPPER_ROLLING_ENGINE_HPP_
#define CTRL_ROLLING_TRAJECTORY__UPPER_ROLLING_ENGINE_HPP_

#include <array>
#include <cstdint>

#include "ctrl_rolling_trajectory/limit_checker.hpp"
#include "ctrl_rolling_trajectory/rolling_types.hpp"
#include "ctrl_rolling_trajectory/session_core.hpp"

namespace ctrl_rolling_trajectory
{

struct UpperEngineTime
{
  std::uint64_t trajectory_time_ns{0U};
  std::uint64_t steady_now_ns{0U};
  std::uint64_t period_ns{0U};
  bool valid{false};
};

struct UpperEngineConfiguration
{
  std::uint64_t maximum_period_ns{2'000'000U};
  std::uint64_t update_timeout_ns{200'000'000U};
  std::uint64_t low_water_guard_ns{2'000'000U};
  std::array<double, ctrl_rolling_trajectory::kAxisCount> stop_deceleration{};
  std::array<double, ctrl_rolling_trajectory::kAxisCount> stop_jerk{};
  std::array<bool, ctrl_rolling_trajectory::kAxisCount> stop_lift{};
};

struct UpperEngineStatus
{
  ctrl_rolling_trajectory::SessionState state{ctrl_rolling_trajectory::SessionState::kNone};
  ctrl_rolling_trajectory::StopReason stop_reason{ctrl_rolling_trajectory::StopReason::kNone};
  std::uint64_t active_generation{0U};
  std::uint64_t active_sequence{}, staged_sequence{}, phase_ns{};
  bool reference_valid{false};
  bool planned_completion{false};
  bool protection_stop{false};
  bool fault{false};
};

class UpperRollingEngine final
{
public:
  bool configure(
    const UpperEngineConfiguration & configuration,
    const ctrl_rolling_trajectory::DynamicEnvelope & envelope);

  bool reset(const ctrl_rolling_trajectory::JointPoint & anchor) noexcept;
  bool stage(const TrajectoryImage & image, std::uint64_t now = 0U) noexcept;
  void commit_staged(std::uint64_t sequence = 0U, std::uint64_t now = 0U) noexcept;
  bool stop_now(std::uint64_t now) noexcept;
  void fail() noexcept;
  void discard_staged() noexcept;
  bool install(const ctrl_rolling_trajectory::TrajectoryImage & image) noexcept
  {
    if (!stage(image)) {
      return false;
    }
    commit_staged();
    return true;
  }
  void request_stop() noexcept
  {
    if (
      status_.state == ctrl_rolling_trajectory::SessionState::kStopping ||
      status_.state == ctrl_rolling_trajectory::SessionState::kHolding ||
      status_.state == ctrl_rolling_trajectory::SessionState::kTerminated) {
      return;
    }
    stop_requested_ = true;
  }

  bool step(const UpperEngineTime & time) noexcept;

  [[nodiscard]] const ctrl_rolling_trajectory::JointPoint & desired() const noexcept
  {
    return desired_;
  }
  [[nodiscard]] const UpperEngineStatus & status() const noexcept { return status_; }
  [[nodiscard]] std::uint64_t origin_steady_ns() const noexcept { return origin_steady_ns_; }

private:
  bool begin_stop(ctrl_rolling_trajectory::StopReason reason, std::uint64_t steady_now_ns) noexcept;
  struct Owner
  {
    std::uint64_t start{}, sequence{};
  };
  std::array<Owner, kTransportMaxPoints> owners_{};
  std::size_t owner_count_{};
  UpperEngineConfiguration configuration_{};
  DynamicEnvelope envelope_{};
  StopEnvelope stop_envelope_{};
  TrajectoryImage image_{};
  std::uint64_t last_update_ns_{}, active_start_ns_{};
  bool tracking_started_{};
  const TrajectoryImage * staged_{};
  ctrl_rolling_trajectory::JointPoint desired_{};

  ctrl_rolling_trajectory::StopTrajectory stop_trajectory_{};
  UpperEngineStatus status_{};
  std::uint64_t last_trajectory_time_ns_{0U};
  std::uint64_t stop_start_steady_ns_{0U};
  bool configured_{false};
  bool has_image_{false};
  bool stop_requested_{false};
  std::uint64_t origin_steady_ns_{0U};
};

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__UPPER_ROLLING_ENGINE_HPP_
