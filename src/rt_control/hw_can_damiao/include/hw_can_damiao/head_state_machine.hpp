#ifndef HW_CAN_DAMIAO__HEAD_STATE_MACHINE_HPP_
#define HW_CAN_DAMIAO__HEAD_STATE_MACHINE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

#include "hw_semantic_components/handshake_phase.hpp"

namespace hw_can_damiao
{

using hw_semantic_components::HandshakePhase;

struct MotorStatus
{
  bool valid{false};
  std::uint8_t status{0U};
  std::chrono::nanoseconds received_at{0};
  double position{};
  double velocity{};
};

struct EnableHome
{
  std::size_t index;
  double lower, upper, target, position_tolerance, stopped_velocity, speed;
  std::chrono::nanoseconds timeout_margin;
};

struct HeadActions
{
  bool seed_hold{false};
  bool send_hold{false};
  bool send_enable{false};
  bool send_disable{false};
  bool send_clear_fault{false};
  bool allow_motion{false};
  bool home_only{false};
};

class HeadStateMachine
{
public:
  HeadStateMachine(
    std::chrono::nanoseconds feedback_timeout, std::chrono::nanoseconds transition_timeout,
    std::optional<EnableHome> home = std::nullopt);

  [[nodiscard]] HeadActions step(
    std::chrono::nanoseconds now, bool enable_requested, std::uint64_t reset_generation,
    const std::array<MotorStatus, 2U> & motors);
  [[nodiscard]] HandshakePhase phase() const noexcept;
  [[nodiscard]] bool fault_latched() const noexcept;
  [[nodiscard]] std::uint64_t handled_reset_generation() const noexcept;
  [[nodiscard]] HeadActions force_fault() noexcept;

private:
  [[nodiscard]] bool all_fresh(
    std::chrono::nanoseconds now, const std::array<MotorStatus, 2U> & motors) const noexcept;
  [[nodiscard]] bool all_received_after_transition(
    const std::array<MotorStatus, 2U> & motors) const noexcept;
  void transition(HandshakePhase phase, std::chrono::nanoseconds now) noexcept;
  [[nodiscard]] HeadActions latch_fault() noexcept;

  std::optional<EnableHome> home_;
  std::chrono::nanoseconds home_deadline_{};
  std::chrono::nanoseconds feedback_timeout_;
  std::chrono::nanoseconds transition_timeout_;
  std::chrono::nanoseconds transition_started_at_{0};
  HandshakePhase phase_{HandshakePhase::disabled};
  bool fault_latched_{false};
  std::uint64_t handled_reset_generation_{0U};
  std::uint64_t pending_reset_generation_{0U};
};

class CommandRateLimiter
{
public:
  explicit CommandRateLimiter(std::chrono::nanoseconds period);

  [[nodiscard]] bool due(std::chrono::nanoseconds now) noexcept;
  void reset() noexcept;

private:
  std::chrono::nanoseconds period_;
  std::optional<std::chrono::nanoseconds> last_emitted_at_;
};

}  // namespace hw_can_damiao

#endif  // HW_CAN_DAMIAO__HEAD_STATE_MACHINE_HPP_
