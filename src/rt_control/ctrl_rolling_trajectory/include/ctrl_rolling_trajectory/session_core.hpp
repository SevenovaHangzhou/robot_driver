#ifndef CTRL_ROLLING_TRAJECTORY__SESSION_CORE_HPP_
#define CTRL_ROLLING_TRAJECTORY__SESSION_CORE_HPP_

#include <array>
#include <cstdint>

#include "ctrl_rolling_trajectory/limit_checker.hpp"
#include "ctrl_rolling_trajectory/stop_profile.hpp"

namespace ctrl_rolling_trajectory
{

enum class StopTrajectoryState : std::uint8_t { kIdle = 0U, kStopping = 1U, kHolding = 2U };

struct StopEnvelope
{
  std::array<double, kAxisCount> deceleration{};
  std::array<double, kAxisCount> jerk{};
  std::array<bool, kAxisCount> lift{};
};

class StopTrajectory
{
public:
  bool configure(const DynamicEnvelope & envelope, const StopEnvelope & stop_envelope) noexcept;
  // Preview and begin use the same synchronized profiles and continuous limits.
  [[nodiscard]] StopReason check(const JointPoint & desired) const noexcept;
  bool begin(const JointPoint & desired) noexcept;
  bool sample(std::uint64_t elapsed_ns, JointPoint & desired) noexcept;

  [[nodiscard]] bool configured() const noexcept;
  [[nodiscard]] StopTrajectoryState state() const noexcept;
  [[nodiscard]] double durationSeconds() const noexcept;
  [[nodiscard]] std::uint64_t durationNs() const noexcept;
  [[nodiscard]] const std::array<double, kAxisCount> & terminalPositions() const noexcept;

private:
  StopReason plan(
    const JointPoint & desired, std::array<StopProfile, kAxisCount> & profiles,
    std::array<double, kAxisCount> & terminal_positions, double & duration_seconds,
    std::uint64_t & duration_ns) const noexcept;
  LimitChecker limit_checker_{};
  StopEnvelope stop_envelope_{};
  JointPoint start_{};
  std::array<StopProfile, kAxisCount> profiles_{};
  std::array<double, kAxisCount> terminal_positions_{};
  double duration_seconds_{0.0};
  std::uint64_t duration_ns_{0U};
  StopTrajectoryState state_{StopTrajectoryState::kIdle};
};

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__SESSION_CORE_HPP_
