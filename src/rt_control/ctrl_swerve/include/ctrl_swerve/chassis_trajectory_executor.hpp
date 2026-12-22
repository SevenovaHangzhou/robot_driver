#ifndef CTRL_SWERVE__CHASSIS_TRAJECTORY_EXECUTOR_HPP_
#define CTRL_SWERVE__CHASSIS_TRAJECTORY_EXECUTOR_HPP_

#include <array>
#include <atomic>
#include <cstdint>

#include "ctrl_swerve/chassis_trajectory_image.hpp"
#include "ctrl_swerve/path_stop.hpp"
#include "infra_triple_buffer/triple_buffer.hpp"

namespace ctrl_swerve
{
enum class ChassisTrajectoryState : std::uint8_t { holding, track, stopping, fault };
enum class ChassisTrajectoryReason : std::uint8_t {
  none,
  stop,
  clock,
  track_end,
  unhealthy,
  time_backwards,
  invariant,
  stop_reserve,
  sample_invalid,
  stale_epoch,
  stale_generation,
  busy,
  late,
  not_ready,
  envelope_mismatch,
  base_changed
};

struct ChassisTrajectoryProgress
{
  std::uint64_t epoch{1};
  ChassisTrajectoryState state{ChassisTrajectoryState::holding};
  std::uint64_t active_sequence{0};
  bool has_pending{false};
  std::uint64_t timeline_revision{};
};

struct ChassisTrajectoryStateView
{
  ChassisTrajectoryProgress progress{};
  std::uint64_t pending_sequence{0};
  std::int64_t active_start_ros_ns{0};
  std::int64_t pending_start_ros_ns{0};
  std::uint64_t observed_generation{0};
  // Retained through HOLDING so even a transition between two publications is visible.
  std::uint64_t observed_epoch{0}, observed_sequence{0};
  std::uint64_t receipt_generation{0};
  bool observed_installed{false};
  std::uint64_t active_epoch{0};
  ChassisTrajectoryReason candidate_rejection{ChassisTrajectoryReason::none};
  ChassisTrajectoryReason stop_reason{ChassisTrajectoryReason::none};
  double phase_s{0.0};
  double stop_elapsed_s{0.0};
  double stop_duration_s{0.0};
  bool reference_valid{true};
  coordinated::Sample reference{};
  std::int64_t published_at_steady_ns{0};
};

class ChassisTrajectoryExecutor
{
public:
  ChassisTrajectoryExecutor(const coordinated::Limits & limits, double handoff_margin_s) noexcept;
  // Lifecycle boundary only: producer and consumer must both be quiescent.
  void reset(
    std::uint64_t epoch, const std::array<double, kSwerveModuleCount> & angles,
    std::int64_t steady_now_ns = 0) noexcept;

  // One serialized non-RT producer. The installed image belongs to RT alone.
  ChassisTrajectoryImage & writing_image() noexcept { return images_.writingSlot(); }
  void publish_image() noexcept { images_.publish(); }
  void request_stop(std::uint64_t epoch) noexcept
  {
    stop_request_.store(epoch, std::memory_order_release);
  }
  const ChassisTrajectoryStateView * acquire_state() noexcept { return states_.acquire(); }
  // A bounded single attempt; false means a publication raced this read, so admission retries later.
  bool read_progress(ChassisTrajectoryProgress & progress) const noexcept;

  // RT owner only. Direct installation and the standalone exchange share all RT checks.
  bool try_install(const ChassisTrajectoryImage & candidate, std::int64_t steady_now_ns) noexcept;
  const ChassisTrajectoryStateView & stop_now(std::int64_t steady_now_ns) noexcept;
  const ChassisTrajectoryStateView & state() const noexcept { return view_; }
  coordinated::Phase phase() const noexcept;
  double track_remaining_s() const noexcept;
  const ChassisTrajectoryStateView & step(std::int64_t steady_now_ns, bool healthy) noexcept;

private:
  void fault(ChassisTrajectoryReason reason) noexcept;
  void begin_stop(ChassisTrajectoryReason reason, std::int64_t steady_now_ns) noexcept;
  void receive_image(const ChassisTrajectoryImage * image, std::int64_t steady_now_ns) noexcept;
  void advance_timeline(std::int64_t plan_now_ns) noexcept;
  void publish_state(std::int64_t steady_now_ns) noexcept;
  void hold() noexcept;

  coordinated::Limits limits_{};
  double handoff_margin_s_{0.0};
  infra_triple_buffer::TripleBuffer<ChassisTrajectoryImage> images_{};
  infra_triple_buffer::TripleBuffer<ChassisTrajectoryStateView> states_{};
  coordinated::Timeline installed_{};
  bool has_active_{false};
  bool have_time_{false}, has_clock_anchor_{false};
  std::int64_t previous_steady_ns_{0};
  std::int64_t clock_anchor_ros_ns_{0}, clock_anchor_steady_ns_{0};
  std::int64_t stop_start_steady_ns_{0};
  coordinated::PathStop stop_{};
  coordinated::Phase braking_phase_{};
  ChassisTrajectoryStateView view_{};
  std::atomic<std::uint64_t> stop_request_{0U};
  std::atomic<std::uint64_t> progress_revision_{0U};
  std::atomic<std::uint64_t> epoch_{1U};
  std::atomic<ChassisTrajectoryState> state_{ChassisTrajectoryState::holding};
  std::atomic<std::uint64_t> active_sequence_{0U};
  std::atomic<bool> has_pending_{false};
  std::atomic<std::uint64_t> timeline_revision_{0U};
};
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<ChassisTrajectoryState>::is_always_lock_free);
static_assert(std::atomic<bool>::is_always_lock_free);
}  // namespace ctrl_swerve
#endif  // CTRL_SWERVE__CHASSIS_TRAJECTORY_EXECUTOR_HPP_
