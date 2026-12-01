#ifndef CTRL_SWERVE__TRAJECTORY_EXECUTOR_HPP_
#define CTRL_SWERVE__TRAJECTORY_EXECUTOR_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>
#include "ctrl_swerve/coordinated_trajectory.hpp"

namespace ctrl_swerve::coordinated
{
// Wire-independent executor. ROS deserialization and configuration stay outside the RT path.
struct TrajectoryCommand
{
  std::uint64_t epoch{0}, sequence{0}, base_sequence{0};
  std::int64_t start_ns{0}, deadline_ns{0};
  std::int64_t original_start_ros_ns{0}, original_deadline_ros_ns{0};
  TrajectoryRequest request{};
};

enum class ExecutionPhase : std::uint8_t { track = 1, stopping = 2, holding = 3, fault = 4 };
enum class CommandResult : std::uint8_t {
  none = 0, validating = 1, staged = 2, activated = 3, stopped = 4, rejected = 5, canceled = 6
};
enum class RejectReason : std::uint8_t {
  none = 0, session = 1, epoch = 2, sequence = 3, not_ready = 4, busy = 5,
  clock_unconfirmed = 7, clock_jump = 8, late = 9, expired = 10, base_changed = 11,
  geometry = 12, continuity = 13, limit = 14, stop_reserve = 15,
  stop_requested = 16, track_end = 17, disabled = 18, fault = 19, operation = 20
};
struct ExecutorState
{
  std::uint64_t epoch{1}, active_epoch{0}, active_sequence{0}, staged_sequence{0};
  std::uint64_t last_consumed_sequence{0}, last_epoch{0}, last_sequence{0};
  ExecutionPhase phase{ExecutionPhase::holding};
  CommandResult result{CommandResult::none};
  RejectReason reason{RejectReason::none}, stop_reason{RejectReason::none};
  Phase motion{};
  Sample reference{};
  bool reference_valid{false};
  std::int64_t active_start_ros_ns{0}, active_deadline_ros_ns{0};
  std::int64_t staged_start_ros_ns{0}, staged_deadline_ros_ns{0};
  std::int64_t active_start_ns{0}, active_deadline_ns{0}, staged_start_ns{0}, staged_deadline_ns{0};
  double track_remaining_s{0.0}, authorization_remaining_s{0.0};
};

class TrajectoryExecutor
{
public:
  TrajectoryExecutor(const Geometry & geometry, const Limits & limits, double update_margin_s);
  ~TrajectoryExecutor();
  TrajectoryExecutor(const TrajectoryExecutor &) = delete;
  TrajectoryExecutor & operator=(const TrajectoryExecutor &) = delete;
  // Lifecycle calls require the RT update to be quiescent.
  void activate(const std::array<double, 4> & angles);
  void deactivate();
  // Single non-RT producer. STOP is an independent atomic fast path.
  bool submit(const TrajectoryCommand & command);
  void request_stop(std::uint64_t epoch, std::uint64_t sequence) noexcept;
  // RT only. No locks, allocation, interval arithmetic or waiting for worker completion.
  const ExecutorState & step(
    std::int64_t now_ns, bool healthy, bool clock_valid, bool measured_stopped = true) noexcept;
  std::uint64_t epoch() const noexcept { return epoch_.load(std::memory_order_acquire); }
  std::uint64_t inflight_sequence() const noexcept;

private:
  enum SlotState : unsigned { free_slot, writing, requested, calculating, completed, active_slot };
  struct Slot
  {
    std::atomic<unsigned> state{free_slot};
    TrajectoryCommand command{};
    Trajectory trajectory{};
    BuildStatus admission{BuildStatus::invalid_input};
  };
  void work();
  void invalidate(RejectReason reason, std::int64_t now_ns, bool fault) noexcept;
  bool start_stop(std::int64_t now_ns) noexcept;
  bool continuous(const Sample & first, const Sample & next) const noexcept;
  void release_staged() noexcept;
  Geometry geometry_;
  Limits limits_;
  double update_margin_s_;
  std::array<Slot, 2> slots_{};
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::atomic<std::uint64_t> epoch_{1}, inflight_{0};
  std::atomic<std::uint64_t> pending_stop_epoch_{0};
  ExecutorState state_{};
  int active_{-1}, staged_{-1};
  PhaseStop stop_{};
  std::int64_t stop_started_ns_{0}, previous_ns_{0};
};
}  // namespace ctrl_swerve::coordinated
#endif  // CTRL_SWERVE__TRAJECTORY_EXECUTOR_HPP_
