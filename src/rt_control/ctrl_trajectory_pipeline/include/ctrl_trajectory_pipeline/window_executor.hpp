#ifndef CTRL_TRAJECTORY_PIPELINE__WINDOW_EXECUTOR_HPP_
#define CTRL_TRAJECTORY_PIPELINE__WINDOW_EXECUTOR_HPP_

#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include "ctrl_trajectory_pipeline/admitted_point_stream.hpp"
#include "ctrl_trajectory_pipeline/state.hpp"
#include "ctrl_trajectory_pipeline/pipeline/trajectory_types.hpp"
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ctrl_trajectory_pipeline
{
namespace ci = ctrl_trajectory_interpolation;
struct WindowExecutorConfiguration
{
  std::size_t joints, window_capacity, window_high_water, discard_budget;
  double max_window_seconds;
  std::int64_t prefill_ns;
  std::size_t max_retained_bytes, event_capacity;
  // Stream stop-reaction guard from the allowed update period. Startup/refill
  // targets max(prefill_ns, 2*reserve_ns); zero preserves the original default.
  std::int64_t reserve_ns{};
};
enum class WindowReplacement { Whole, FullWindow };
struct WindowStageRequest
{
  std::uint64_t request_id{}, session_id{}, base_request_id{};
  std::int64_t origin_ns{}, commit_deadline_ns{}, earliest_changed_ns{};
  double first_time_seconds{};
  // Whole zero-stamp commands start their full relative curve at RT commit.
  // Requires first_time_seconds=0; FullWindow replacements keep their old origin.
  bool start_on_commit{};
  // A scheduled whole splice must switch on the first RT cycle crossing its
  // origin. A candidate that arrives or becomes ready later is rejected.
  bool require_first_tick{};
  WindowReplacement replacement{WindowReplacement::Whole};
  std::shared_ptr<const ci::PreparedTrajectory> trajectory;
  // Non-RT reference counting only. The caller reports the context's retained
  // allocation size, including its variable arrays, for the shared memory budget.
  std::shared_ptr<const void> context;
  std::size_t context_bytes{};
  // Non-RT memory retained by other pending preparation tasks. Charged during
  // stage admission, but owned/reclaimed by the caller, not by this executor.
  std::size_t external_retained_bytes{};
  // Used only when both curve sources are null: one explicit point at origin_ns.
  JointState stationary;
  // Alternative to trajectory; published prefixes can advance after stage().
  std::shared_ptr<const AdmittedPointStream> admitted_stream;
};
enum class WindowStageCode { Staged, Invalid, Full, BudgetExceeded, WrongSession };
struct WindowStageReceipt
{
  WindowStageCode code;
  std::uint64_t request_id{};
};
enum class WindowEventKind { Committed, Rejected, Cancelled, Retired };
enum class WindowEventReason {
  None,
  Superseded,
  DeadlineMissed,
  BaseMismatch,
  SessionMismatch,
  WorkerFailure,
  ExplicitCancel,
  Reset,
  EventOverflow
};
struct WindowEvent
{
  WindowEventKind kind;
  WindowEventReason reason;
  std::uint64_t request_id{}, session_id{};
  bool was_active{};
};
enum class WindowTakeStatus { Sample, Terminal, Holding, Waiting, Empty, Fault };
struct WindowTakeResult
{
  WindowTakeStatus status;
  std::uint64_t request_id{}, session_id{};
  std::int64_t origin_ns{};  // Effective origin, including start_on_commit rebasing.
  const void * context{};
  bool switched{};
  double ready_until_seconds{}, admitted_until_seconds{};
};

// Three fixed version slots. One serialized non-RT ingress owner calls stage,
// reduce_context_bytes, try_event and reclaim. One permanent worker calls step. One RT
// owner calls take/cancel/reset_session. No method creates or joins a thread.
// FullWindow callers must already validate the unchanged prefix against the base;
// this class checks its identity and commit deadline, not the Rolling wire policy.
class WindowExecutor
{
public:
  explicit WindowExecutor(const WindowExecutorConfiguration &);
  ~WindowExecutor();  // Non-RT, after worker and RT owners have stopped.
  WindowExecutor(const WindowExecutor &) = delete;
  WindowExecutor & operator=(const WindowExecutor &) = delete;

  WindowStageReceipt stage(WindowStageRequest);  // Non-RT allocation/preparation.
  // Non-RT ingress owner only, after releasing context-owned allocations. The
  // identity must match the still-retained request. Equal charges are a no-op;
  // increases and mismatches fail without changing the budget. Does not reclaim.
  bool reduce_context_bytes(
    std::uint64_t request_id, const void * expected_context,
    std::size_t new_context_bytes) noexcept;
  // Atomic fixed-slot cancellation; may be called by ingress or RT.
  bool cancel_request(std::uint64_t request_id) noexcept;
  trajectory_pipeline::WorkReport step(trajectory_pipeline::WorkBudget) noexcept;
  // Absolute time need not lie on a 1 ms grid. Returned context remains valid
  // until the next RT call that retires this active version; never retain it.
  WindowTakeResult take(std::int64_t now_ns, ci::StateView) noexcept;
  // RT owner shutdown/stop: retires all versions as Reset, never fabricates an
  // explicit user cancellation for unrelated pending requests. No release.
  void cancel() noexcept;
  void reset_session(std::uint64_t session_id) noexcept;  // RT epoch handoff.
  bool try_event(WindowEvent &) noexcept;                 // Non-RT, single SPSC consumer.
  std::size_t reclaim() noexcept;  // Non-RT; requires both worker and RT retirement acks.
  std::size_t retained_bytes() const noexcept;
  std::uint64_t session_id() const noexcept;
  std::uint64_t active_request_id() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_trajectory_pipeline
#endif
