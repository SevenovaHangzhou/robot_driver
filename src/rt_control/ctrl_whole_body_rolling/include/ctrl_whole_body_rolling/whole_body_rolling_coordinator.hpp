#ifndef CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_COORDINATOR_HPP_
#define CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_COORDINATOR_HPP_

#include "ctrl_whole_body_rolling/whole_body_rolling_types.hpp"

namespace ctrl_whole_body_rolling
{

class WholeBodyRollingCoordinator final
{
public:
  [[nodiscard]] bool begin(
    const ActivationSession & activation_session, std::uint64_t generation,
    std::uint64_t epoch) noexcept;

  [[nodiscard]] InstallResult prepare(const WholeBodyCandidate & candidate) noexcept;

  [[nodiscard]] InstallResult install(bool upper_ready, bool base_ready) noexcept;

  void request_stop(StopSide first_stop_side, WholeBodyOutcome outcome) noexcept;

  [[nodiscard]] WholeBodyDecision decide(
    const EngineStatus & upper, const EngineStatus & base) noexcept;

  [[nodiscard]] const RollingIdentity & identity() const noexcept { return identity_; }
  [[nodiscard]] std::uint64_t timeline_revision() const noexcept { return timeline_revision_; }
  [[nodiscard]] std::uint64_t last_consumed_sequence() const noexcept
  {
    return last_consumed_sequence_;
  }
  [[nodiscard]] bool has_pending_candidate() const noexcept { return pending_; }
  [[nodiscard]] WholeBodyOutcome outcome() const noexcept { return outcome_; }
  [[nodiscard]] StopSide first_stop_side() const noexcept { return first_stop_side_; }
  [[nodiscard]] bool upper_final() const noexcept { return upper_final_; }
  [[nodiscard]] bool base_final() const noexcept { return base_final_; }
  [[nodiscard]] bool combined() const noexcept { return combined_; }
  [[nodiscard]] bool stop_latched() const noexcept { return stop_latched_; }

private:
  [[nodiscard]] bool same_identity(const RollingIdentity & candidate) const noexcept;
  [[nodiscard]] bool normal_completion(const EngineStatus & status) const noexcept;
  [[nodiscard]] bool protected_stop(const EngineStatus & status) const noexcept;
  [[nodiscard]] bool fault(const EngineStatus & status) const noexcept;

  RollingIdentity identity_{};
  WholeBodyCandidate pending_candidate_{};
  std::uint64_t timeline_revision_{0U};
  std::uint64_t last_consumed_sequence_{0U};
  std::uint64_t upper_sequence_{0U}, base_sequence_{0U};
  bool active_{false};
  bool pending_{false};
  WholeBodyOutcome outcome_{WholeBodyOutcome::none};
  StopSide first_stop_side_{StopSide::none};
  bool upper_installed_{false};
  bool base_installed_{false};
  bool upper_final_{false};
  bool base_final_{false};
  bool combined_{false};
  bool stop_latched_{false};
};

}  // namespace ctrl_whole_body_rolling

#endif  // CTRL_WHOLE_BODY_ROLLING__WHOLE_BODY_ROLLING_COORDINATOR_HPP_
