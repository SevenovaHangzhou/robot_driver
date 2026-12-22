#ifndef CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_TYPES_HPP_
#define CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_TYPES_HPP_

#include <array>
#include <cstdint>

namespace ctrl_whole_body_rolling
{

using ActivationSession = std::array<std::uint8_t, 16U>;

struct RollingIdentity
{
  ActivationSession activation_session{};
  std::uint64_t generation{0U};
  std::uint64_t epoch{0U};
  std::uint64_t sequence{0U};
  std::uint64_t base_revision{0U};
};

[[nodiscard]] bool same_session_generation_epoch(
  const RollingIdentity & left, const RollingIdentity & right) noexcept;

enum class EnginePhase : std::uint8_t { holding = 0U, tracking = 1U, stopping = 2U, fault = 3U };

enum class EngineStopCause : std::uint8_t {
  none = 0U,
  planned_completion = 1U,
  protected_stop = 2U,
  fault = 3U
};

struct EngineStatus
{
  EnginePhase phase{EnginePhase::holding};
  EngineStopCause stop_cause{EngineStopCause::none};
  std::uint64_t active_sequence{0U};
  std::uint64_t timeline_revision{0U};
  bool reference_valid{false};
  bool measured_stopped{false};
};

struct WholeBodyTimeFrame
{
  std::uint64_t steady_now_ns{0U};
  std::uint64_t steady_period_ns{0U};
  bool valid{false};
};

struct WholeBodyCandidate
{
  RollingIdentity identity{};
  bool upper_present{false};
  bool base_present{false};
  bool upper_preserved{false};
  bool base_preserved{false};
  bool upper_final{false};
  bool base_final{false};
  bool independent{false};
  std::uint64_t grant_generation{};
};

enum class InstallResult : std::uint8_t {
  accepted = 0U,
  invalid_identity = 1U,
  stale_sequence = 2U,
  busy = 3U,
  incomplete = 4U,
  engine_not_ready = 5U
};

enum class WholeBodyOutcome : std::uint8_t {
  none = 0U,
  running = 1U,
  completed = 2U,
  canceled = 3U,
  protected_stop = 4U,
  fault = 5U
};

enum class StopSide : std::uint8_t { none = 0U, upper = 1U, base = 2U, both = 3U };

struct WholeBodyDecision
{
  bool request_upper_stop{false};
  bool request_base_stop{false};
  WholeBodyOutcome outcome{WholeBodyOutcome::none};
  StopSide first_stop_side{StopSide::none};
};

}  // namespace ctrl_whole_body_rolling

#endif  // CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_TYPES_HPP_
