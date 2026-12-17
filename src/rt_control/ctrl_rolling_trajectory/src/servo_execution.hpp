#ifndef CTRL_ROLLING_TRAJECTORY__SERVO_EXECUTION_HPP_
#define CTRL_ROLLING_TRAJECTORY__SERVO_EXECUTION_HPP_

#include <atomic>
#include <array>
#include <cstddef>
#include <cstdint>
#include "ctrl_rolling_trajectory/latest_snapshot_exchange.hpp"
#include "ctrl_rolling_trajectory/session_core.hpp"

namespace ctrl_rolling_trajectory
{
namespace servo
{
using Time = std::uint64_t;
using Values = std::array<double, kAxisCount>;
constexpr std::size_t kArmAxes = 7U;
constexpr std::size_t kBothAxes = 2 * kArmAxes;
static_assert(kBothAxes + 1 == kAxisCount);
enum class Group { Right, Left, IndependentBoxes, SharedBox };
enum class Side { None, Right, Left };
enum class Stage { Tracking, Holding };
constexpr bool participates(Group g, std::size_t i) noexcept
{
  return i < kBothAxes &&
         (g == Group::IndependentBoxes || (i < kArmAxes ? g == Group::Right : g == Group::Left));
}
struct SourceBinding
{
  Time session{}, calibration{}, permit{}, permit_end_ns{};
};
struct SourceFrame
{
  Time session{}, calibration{}, permit{}, sequence{}, stamp_ns{}, valid_until_ns{};
  Stage stage{Stage::Tracking};
};
struct SideHold
{
  Side side{Side::None};
  Time request_id{}, confirmed_ns{};
  bool command_held{}, measured_stopped{};
};

struct Limits
{
  DynamicEnvelope motion{};
  StopEnvelope stop{};
  Values motion_jerk{}, tracking_error{}, anchor_error{}, settled_velocity{}, sample_travel{};
  Time min_period_ns{}, max_period_ns{}, max_feedback_age_ns{}, max_feedback_gap_ns{};
  Time max_source_age_ns{}, watchdog_ns{}, settle_ns{}, max_pair_skew_ns{};
};

struct Session
{
  Time owner{}, epoch{}, id{}, model{}, calibration{}, payload{}, scene{}, permit{};
  Time valid_until_ns{};
  // A synthetic, pre-approved joint box including the entire stopping path.
  Values lower{}, upper{};
  Group group{Group::Right};
  std::array<SourceBinding, 2> bindings{};  // right, left for independent boxes
  Time hold_timeout_ns{};
};

struct Feedback
{
  Time frame{}, stamp_ns{};
  Values position{}, velocity{};
};

struct Target
{
  Time owner{}, epoch{}, session{}, permit{}, sequence{}, sample_id{}, source_ns{};
  Time valid_until_ns{}, feedback_frame{};
  Values velocity{}, measured_anchor{};
  Time model{}, calibration{}, payload{}, scene{};
  std::array<SourceFrame, 2> sources{};
  Time hold_id{};
};

enum class Phase { Idle, Ready, Tracking, Stopping, Held, Fault };
enum class Reason {
  None,
  Operator,
  Revoked,
  TargetExpired,
  Watchdog,
  Permit,
  Limit,
  Feedback,
  TrackingError,
  Clock,
  Solver,
  HoldLost,
  HoldTimeout,
  WriteFailure
};
enum class Acceptance { Accepted, Inactive, Identity, Stale, Expired, Invalid, Anchor, Speed };
enum class WriteResult { Confirmed, Failed, Unknown };

struct Status
{
  Phase phase{Phase::Idle};
  Reason reason{Reason::None};
  Time cycle{}, adopted{}, first_written{}, written_sequence{}, source_age_ns{};
  bool settled{}, limited{};
  JointPoint command{};
  SideHold hold{};
  std::array<SourceFrame, 2> adopted_sources{};
};

// T0: one serialized target producer and one execution owner. Lifecycle operations
// require both to be quiescent. All timestamps are in the same monotonic domain.
// A successful writer call is the offline test harness' simulated confirmation.
class ServoExecution
{
public:
  using Writer = WriteResult (*)(void *, Time, const JointPoint &) noexcept;
  bool configure(const Limits &) noexcept;
  // The non-RT owner supplies a complete, consecutive standstill window.
  bool acquire(
    const Session &, const JointPoint & hold, const Feedback * window, std::size_t count,
    Time now) noexcept;
  bool release(Time owner, Time epoch, const Feedback &, Time now) noexcept;
  Acceptance submit(const Target &, const Feedback &, Time now) noexcept;
  bool requestHold(Side side, Time request_id) noexcept;
  void requestStop(bool revoke = false) noexcept;
  bool tick(
    Time now, const Feedback &, Writer, void * context, bool confirm_anchor = false) noexcept;
  const Status & status() const noexcept { return status_; }  // execution owner only
  Time received() const noexcept { return received_.load(std::memory_order_acquire); }

private:
  struct Frame
  {
    Target target{};
    Time received_ns{};
    Reason gap{Reason::None};
  };
  Acceptance validatePair(Target &, Time now) const noexcept;
  Reason track(Time dt, JointPoint & next) noexcept;
  bool holdStable(const Feedback &) const noexcept;
  void observeHold(const Feedback &, Time now) noexcept;
  bool fresh(const Feedback &, Time now) const noexcept;
  bool matches(const Values &, const Values &, const Values &) const noexcept;
  bool stationary(const Feedback &) const noexcept;
  Reason advance(const Values & velocity, Time dt, JointPoint & next) noexcept;
  bool fault(Reason) noexcept;
  void stop(Reason) noexcept;
  void settle(const Feedback &) noexcept;
  Limits limits_{};
  Session session_{};
  Status status_{};
  DynamicEnvelope region_{};
  StopTrajectory brake_{}, pause_{};
  std::array<SourceFrame, 2> last_pair_{};
  // Published once per session by the serialized producer.
  Time hold_id_{};
  std::atomic<Side> hold_request_{Side::None};
  // Only the update thread changes the pause trajectory and timing.
  Time pause_elapsed_{}, pause_held_since_{}, stable_since_{};
  std::atomic<Time> confirmed_ns_{0};
  bool pausing_{};
  LatestSnapshotExchange<Frame> targets_{};
  Frame active_{};
  Values sample_origin_{};
  Time acquired_ns_{}, last_tick_{}, last_frame_{}, last_stamp_{}, stop_elapsed_{},
    settled_since_{};
  Time settled_frame_{}, held_since_{};
  Time source_floor_{}, sample_floor_{}, receive_floor_{};
  Time source_deadline_{};
  Reason gap_{Reason::None};
  std::atomic<Time> received_{0};
  std::atomic<unsigned> stop_request_{0};
  std::atomic<bool> accepting_{false};
  bool configured_{false};
};
static_assert(std::atomic<Time>::is_always_lock_free);
static_assert(std::atomic<unsigned>::is_always_lock_free);
static_assert(std::atomic<Side>::is_always_lock_free);
static_assert(std::atomic<bool>::is_always_lock_free);
}  // namespace servo
}  // namespace ctrl_rolling_trajectory
#endif
