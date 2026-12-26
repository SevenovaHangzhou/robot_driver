#ifndef CTRL_ENABLE_MANAGER__PROTECTIVE_STOP_CORE_HPP_
#define CTRL_ENABLE_MANAGER__PROTECTIVE_STOP_CORE_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace ctrl_enable_manager
{

// Domain-internal B-方案 latch. It owns permission state only; each motion controller owns
// its bounded stop and reports the resulting hold/failure state back to the manager.
enum class ProtectiveStopState : std::uint8_t {
  kNormal = 0U,
  kStopping = 1U,
  kHeld = 2U,
  kUnconfirmed = 3U,
  // Internal transition: motion is never admitted while this state is visible.
  kReleasing = 4U
};

enum class ProtectiveStopGroupState : std::uint8_t {
  kUnknown = 0U,
  kStopping = 1U,
  kHeld = 2U,
  kFailed = 3U
};

class ProtectiveStopCore final
{
public:
  static constexpr std::size_t kMaxGroups = 8U;
  static constexpr std::uint64_t kInitialGeneration = 1U;

  // Configuration is a pre-runtime operation. A zero group count is invalid: a stop must not
  // become Held merely because no controller adapter was registered.
  bool configure(std::size_t group_count) noexcept;

  // Returns true only for the first transition from Normal to Stopping. A repeated request is
  // deliberately idempotent and does not regenerate a stop profile or motion generation.
  bool requestStop() noexcept;

  // A group may report its bounded stop progress. Failed/unknown evidence never restores a stop.
  bool reportGroup(std::size_t group, ProtectiveStopGroupState state) noexcept;

  // Release is accepted only after every registered group reported Held. It only opens the
  // permission state with a fresh generation; it never enables drives or resumes old commands.
  bool requestRelease() noexcept;

  [[nodiscard]] ProtectiveStopState state() const noexcept;
  [[nodiscard]] ProtectiveStopGroupState groupState(std::size_t group) const noexcept;
  [[nodiscard]] std::size_t groupCount() const noexcept;
  [[nodiscard]] std::uint64_t motionGeneration() const noexcept;
  [[nodiscard]] bool latched() const noexcept;
  [[nodiscard]] bool releaseAllowed() const noexcept;

  // Every motion producer must present the generation it acquired after release. A token from
  // before a stop remains invalid even if the producer kept publishing during the stop.
  [[nodiscard]] bool motionAllowed(std::uint64_t generation) const noexcept;

private:
  void tryComplete() noexcept;

  std::atomic<ProtectiveStopState> state_{ProtectiveStopState::kNormal};
  std::atomic<std::uint64_t> generation_{kInitialGeneration};
  std::atomic<std::size_t> group_count_{0U};
  std::atomic_bool stop_initializing_{false};
  std::array<std::atomic<ProtectiveStopGroupState>, kMaxGroups> groups_{};
};

}  // namespace ctrl_enable_manager

#endif  // CTRL_ENABLE_MANAGER__PROTECTIVE_STOP_CORE_HPP_
