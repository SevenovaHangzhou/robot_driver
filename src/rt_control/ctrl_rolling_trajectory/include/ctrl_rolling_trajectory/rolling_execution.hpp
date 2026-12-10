#ifndef CTRL_ROLLING_TRAJECTORY__ROLLING_EXECUTION_HPP_
#define CTRL_ROLLING_TRAJECTORY__ROLLING_EXECUTION_HPP_

#include <array>
#include <atomic>
#include <cstdint>

#include "ctrl_rolling_trajectory/rolling_buffer.hpp"
#include "ctrl_rolling_trajectory/rolling_snapshot.hpp"
#include "ctrl_rolling_trajectory/session_core.hpp"

namespace ctrl_rolling_trajectory
{

struct RollingExecutionConfiguration
{
  std::uint64_t nominal_period_ns{0U};
  std::uint64_t maximum_period_ns{0U};
  std::uint64_t replace_lead_ns{0U};
  std::uint64_t update_timeout_ns{0U};
  SchedulingGuard scheduling_guard{};
};

// Called only by the execution thread. The function must be bounded, allocation-free and
// non-blocking. It must return the requested time and generation's q/v, including the old
// prefix when validating a replacement. A failed call must not invalidate the last command.
// The context must outlive this execution. nullptr selects the existing cubic sampler.
// This interface permits a ready-queue provider; the default itself does not use a queue.
struct RollingSampleSource
{
  using Function = bool (*)(
    void * context, const TrajectoryImage & image, std::uint64_t time_ns,
    MonotonicTrajectoryCursor & cursor, JointPoint & desired) noexcept;
  Function sample{nullptr};
  void * context{nullptr};
  using ReadyFunction = StopReason (*)(void * context, std::uint64_t execution_ns) noexcept;
  ReadyFunction readiness{nullptr};
};

struct RollingExecutionView
{
  std::uint64_t session_epoch{0U};
  SessionState session_state{SessionState::kNone};
  StopReason stop_reason{StopReason::kNone};
  std::uint64_t active_generation{0U};
  std::uint64_t execution_time_ns{0U};
  std::uint64_t buffered_until_ns{0U};
  std::uint64_t replaceable_from_ns{0U};
  std::uint64_t published_at_ns{0U};
  JointPoint desired{};
};

// ROS-independent execution policy. It never reads feedback, calls a clock, writes hardware,
// allocates, or starts a thread. RollingBuffer remains the non-RT admission authority; public
// epoch/sequence, ROS time conversion, feedback freshness and query semantics stay in its adapter.
//
// Thread contract:
// * configure/activate/deactivate/startSession must exclude tick and publishState. A production
//   ROS callback MUST NOT call startSession concurrently with update. Its adapter must hand the
//   request to the execution thread or keep the original bounded initial-handoff protocol.
// * tick, desired, view and publishState have one execution-thread owner.
// * publishTrajectory/latestPublicationSequence and readPublishedState/readAdmissionContext
//   each have one serialized non-RT owner; they may run concurrently with tick/publishState.
// * The adapter serializes starting a new session with admission and still rechecks admission
//   immediately before RollingBuffer::commit. An accepted image must have passed RollingBuffer.
//
// Lifecycle operations preserve the last command. A deactivate is not a braking operation.
class RollingExecution
{
public:
  bool configure(
    const RollingExecutionConfiguration & configuration, const DynamicEnvelope & envelope,
    RollingSampleSource source = {}) noexcept;
  bool activate(
    const JointPoint & held_command, const std::array<double, kAxisCount> & actual_positions,
    const std::array<double, kAxisCount> & takeover_tolerances) noexcept;
  void deactivate() noexcept;
  bool startSession(
    std::uint64_t session_epoch, std::uint64_t publication_floor,
    std::int64_t start_ros_ns) noexcept;

  bool publishTrajectory(
    std::uint64_t session_epoch, const TrajectoryImage & image,
    std::uint64_t steady_arrival_ns) noexcept;
  [[nodiscard]] std::uint64_t latestPublicationSequence() const noexcept;

  // tick does not publish a completed state: the sole hardware writer publishes after writing.
  // A false return forbids writing desired as a newly valid command and requires error handling.
  bool tick(
    std::int64_t ros_now_ns, std::uint64_t steady_now_ns, std::int64_t period_ns,
    StopReason requested_stop = StopReason::kNone) noexcept;
  void publishState(std::uint64_t steady_now_ns) noexcept;
  [[nodiscard]] const JointPoint & desired() const noexcept { return view_.desired; }
  [[nodiscard]] const RollingExecutionView & view() const noexcept { return view_; }

  // Atomic progress is available to the serialized admission adapter before a completed
  // publication. Never use view()/desired() from that adapter while tick can run.
  [[nodiscard]] SessionState state() const noexcept
  {
    return live_state_.load(std::memory_order_acquire);
  }
  [[nodiscard]] StopReason stopReason() const noexcept
  {
    return live_stop_reason_.load(std::memory_order_acquire);
  }
  [[nodiscard]] std::uint64_t sessionEpoch() const noexcept
  {
    return live_epoch_.load(std::memory_order_acquire);
  }
  [[nodiscard]] std::uint64_t executionTime() const noexcept
  {
    return live_execution_ns_.load(std::memory_order_acquire);
  }
  bool desiredIsValid(const JointPoint & point) const noexcept;

  const RollingExecutionView & readPublishedState() noexcept;
  bool readAdmissionContext(
    std::uint64_t steady_now_ns, AdmissionContext & context,
    const char ** failure = nullptr) noexcept;

private:
  friend class RollingControllerRtTestPeer;
  enum class ConsumeResult : std::uint8_t { kNoChange, kAccepted, kInvalid };
  ConsumeResult consumeLatest(bool priming) noexcept;
  bool beginStop(StopReason reason) noexcept;
  bool advanceStop(std::int64_t period_ns) noexcept;
  bool advanceTrajectory(std::int64_t period_ns, bool final) noexcept;
  bool sample(
    const TrajectoryImage & image, std::uint64_t time_ns, MonotonicTrajectoryCursor & cursor,
    JointPoint & point) noexcept;
  bool stopDuration(const JointPoint & point, std::uint64_t & duration_ns) const noexcept;
  bool validPeriod(std::int64_t period_ns) const noexcept;
  bool updateReplaceableBoundary() noexcept;
  void storeLiveProgress() noexcept;
  static bool addTime(std::uint64_t value, std::uint64_t increment, std::uint64_t & sum) noexcept;
  static bool elapsedExceeds(std::uint64_t now, std::uint64_t start, std::uint64_t limit) noexcept;

  bool configured_{false};
  std::atomic_bool active_{false};
  RollingExecutionConfiguration configuration_{};
  DynamicEnvelope envelope_{};
  RollingSampleSource source_{};
  long double stop_time_growth_ratio_{1.0L};
  RollingSnapshotExchange trajectory_exchange_{};
  LatestSnapshotExchange<RollingExecutionView> state_exchange_{};
  RollingExecutionView confirmed_view_{};
  RollingExecutionView view_{};
  const TrajectoryImage * active_trajectory_{nullptr};
  MonotonicTrajectoryCursor sampling_cursor_{};
  StopTrajectory stop_trajectory_{};
  std::uint64_t publication_floor_{1U};
  std::uint64_t consumed_publication_{0U};
  std::uint64_t last_arrival_ns_{0U};
  std::uint64_t stop_elapsed_ns_{0U};
  std::int64_t start_ros_ns_{0};
  std::atomic<std::uint64_t> live_epoch_{0U};
  std::atomic<std::uint64_t> live_generation_{0U};
  std::atomic<std::uint64_t> live_execution_ns_{0U};
  std::atomic<std::uint64_t> live_replaceable_ns_{0U};
  std::atomic<SessionState> live_state_{SessionState::kNone};
  std::atomic<StopReason> live_stop_reason_{StopReason::kNone};
};

static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<SessionState>::is_always_lock_free);

}  // namespace ctrl_rolling_trajectory

#endif  // CTRL_ROLLING_TRAJECTORY__ROLLING_EXECUTION_HPP_
