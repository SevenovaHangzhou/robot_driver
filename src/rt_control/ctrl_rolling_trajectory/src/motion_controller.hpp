#ifndef CTRL_ROLLING_TRAJECTORY__MOTION_CONTROLLER_HPP_
#define CTRL_ROLLING_TRAJECTORY__MOTION_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>
#include "ctrl_rolling_trajectory/axis_set.hpp"
#include "ctrl_rolling_trajectory/rolling_execution.hpp"
#include "servo_execution.hpp"

namespace ctrl_rolling_trajectory::servo
{
// In-process M2 adapter. Never registers a ROS topic or claims a command interface.
enum class Output { Disabled, Shadow, Mock };
enum class Mode { Free, Servo, Rolling, External, Fault };
enum class Result {
  Accepted,
  Disabled,
  Busy,
  WrongEpoch,
  WrongOwner,
  Invalid,
  Late,
  Stale,
  Stopping,
  Unsettled,
  Fault,
  Repeated
};
enum class Stop { None, Finish, Revoke, Capacity };

struct Key
{
  Time owner{}, task{}, source{}, epoch{};
  bool operator==(const Key & b) const noexcept
  {
    return owner == b.owner && task == b.task && source == b.source && epoch == b.epoch;
  }
};
struct Config
{
  Output output{Output::Disabled};
  Limits limits{};
  BufferConfiguration buffer{};
  RollingExecutionConfiguration rolling{};
  JointNames joints{};
  std::size_t trace_capacity{};
  Time settle_timeout_ns{};
};
struct ServoInput
{
  Key key{};
  Session permission{};
  Target target{};
  // Single arm: seven packed names/velocities. Pair: fourteen in one frame.
  // Names map to the configured right, left, lift protocol order.
  std::array<std::string, kBothAxes> names{};
  bool retain_task{};
};
struct RollingInput
{
  Key key{};
  Time sequence{}, replace_ns{};
  // Relative times as on M-09. Only the gateway may bind an ingress key.
  std::vector<JointPoint> points{};
  bool final{};
};
struct State
{
  Mode mode{Mode::Free};
  Key key{};
  Time received{}, adopted{}, first_write{}, writes{}, elapsed_ns{}, age_ns{}, stop_id{};
  Time trace_id{}, feedback_stamp{}, first_change{}, predictions{}, written_sequence{};
  Stop stop{Stop::None};
  Reason reason{Reason::None};
  StopReason rolling_reason{StopReason::kNone};
  bool limited{}, command_held{}, measured_stopped{}, retained{}, shadow{}, complete{};
  JointPoint command{};
  Values actual{}, error{};
  Group group{Group::Right};
  SideHold hold{};
  std::array<SourceFrame, 2> adopted_sources{};
};
struct Sample
{
  Time write_sequence{}, relative_ns{};
  JointPoint reference{};
  Values actual{};
};
struct ExecutedTrace
{
  Key key{};
  Time trace_id{}, last_write{};
  JointNames names{};
  Group group{Group::Right};
  std::vector<Sample> samples{};
  bool complete{}, shadow{};
};

class MotionController
{
public:
  using Writer = ServoExecution::Writer;
  MotionController();
  ~MotionController();
  // configure/restart/destruction require a quiescent gateway and update loop.
  bool configure(
    const Config &, const JointPoint &, Time first_epoch, Writer = nullptr, void * = nullptr);
  Result servo(const ServoInput &, const Feedback *, std::size_t, Time);
  Result rolling(const RollingInput &, const Feedback *, std::size_t, Time);
  Result holdSide(const Key &, Side, Time request_id);
  Result stop(const Key &, Time request_id, bool revoke = false);
  // External mode switch uses the same reservation as motion, not a check-then-act.
  Result reserveExternal(const Key &);
  Result releaseExternal(const Key &, const JointPoint &, const Feedback *, std::size_t, Time);
  Result releaseTask(const Key &, const Values & expected_q, const Feedback *, std::size_t, Time);
  Result handoffRolling(
    const Key &, const Values & expected_q, const RollingInput &, const Feedback *, std::size_t,
    Time);
  State state();
  Time epoch();
  bool trace(const Key &, ExecutedTrace &);
  // Sole update owner. No locks, allocation, ROS or reclamation.
  bool update(Time now, const Feedback &) noexcept;

private:
  struct Run;
  Result admitRolling(const RollingInput &, const Feedback *, std::size_t, Time, bool handoff);
  Result heldTask(const Key &, const Values &, const Feedback *, std::size_t, Time) const;
  static bool validKey(const Key &) noexcept;
  bool stationary(const JointPoint &, const Feedback *, std::size_t, Time) const noexcept;
  Result gate(Mode, const Key &) const noexcept;
  void collect();
  void claim(std::unique_ptr<Run>);
  void retire();
  static WriteResult writeServo(void *, Time, const JointPoint &) noexcept;
  bool record(Run &, Time, const Feedback &, const JointPoint &) noexcept;
  bool fail(Run &, Reason) noexcept;
  bool stepRolling(Run &, Time, const Feedback &, Time) noexcept;
  bool stepServo(Run &, Time, const Feedback &) noexcept;
  bool settle(Run &, Time, const Feedback &) noexcept;
  Config cfg_{};
  Writer writer_{};
  void * context_{};
  std::mutex ingress_;
  Time epoch_{};
  JointPoint hold_{};
  Key external_{};
  State latest_{};
  std::unique_ptr<Run> run_, completed_;
  std::atomic<Run *> pending_{nullptr};
  Run * active_{};
  bool failed_{};
  std::size_t brake_reserve_{};
};
}  // namespace ctrl_rolling_trajectory::servo
#endif
