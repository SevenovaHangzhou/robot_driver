#ifndef CTRL_SWERVE__TWIST_EXECUTOR_HPP_
#define CTRL_SWERVE__TWIST_EXECUTOR_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <thread>

#include "ctrl_swerve/twist_governor.hpp"

namespace ctrl_swerve::coordinated
{
// Body Twist streaming through the governor. A non-RT worker plans every target change with
// plan_from_plan() from the executing plan at a future handoff time; the RT step only samples,
// swaps at the handoff instant and, when the Twist stream goes stale, brakes the active plan
// with begin_plan_stop(). Planning never runs in the RT step.
struct TwistTiming
{
  // The worker branches at (latest RT time + lead). Must exceed the worst planning time.
  double handoff_lead_s{0.0};
  // The RT step stops a moving plan when the newest Twist is older than this.
  double command_timeout_s{0.0};
  // A failed plan for an unchanged target is retried after this interval.
  double retry_interval_s{0.05};
};

enum class TwistPhase : std::uint8_t { holding = 0, transition = 1, stopping = 2, blocked = 3 };
enum class TwistReject : std::uint8_t { none = 0, late = 1, base_changed = 2, continuity = 3 };

struct TwistExecutorState
{
  TwistPhase phase{TwistPhase::blocked};
  Sample reference{};
  bool reference_valid{false};
  std::uint64_t active_plan{0};
  TransitionStrategy strategy{TransitionStrategy::direct};
  BodyVector target{};
  double time_to_target_s{0.0};
  TwistReject last_reject{TwistReject::none};
  std::uint64_t rejected_plans{0};
};

struct TwistWorkerStatistics
{
  std::uint64_t plans{0}, infeasible{0};
  double last_plan_s{0.0}, max_plan_s{0.0};
};

class TwistExecutor
{
public:
  TwistExecutor(const Geometry & geometry, const Limits & limits, const GovernorOptions & options,
    const TwistTiming & timing);
  ~TwistExecutor();
  TwistExecutor(const TwistExecutor &) = delete;
  TwistExecutor & operator=(const TwistExecutor &) = delete;
  // Lifecycle calls require the RT step to be quiescent.
  void activate(const std::array<double, kSwerveModuleCount> & angles);
  void deactivate();
  // Non-RT, any thread; the newest target wins. received_ns uses the RT step's clock.
  void set_target(const BodyVector & target, std::int64_t received_ns);
  // RT only: no locks, allocation or planning. hold_angles seed the rest plan after a block.
  const TwistExecutorState & step(std::int64_t now_ns, bool healthy,
    const std::array<double, kSwerveModuleCount> & hold_angles) noexcept;
  TwistWorkerStatistics statistics() const noexcept;

private:
  // Only the worker frees slots and only the claimer of a free slot writes it, so a slot the
  // worker is reading can never be rewritten underneath it.
  enum SlotState : unsigned { free_slot, writing, ready, staged, active, retired };
  struct Slot
  {
    std::atomic<unsigned> state{free_slot};
    TransitionPlan plan{};
    std::int64_t start_ns{0};
    std::uint64_t id{0}, base_id{0};
    BodyVector target{};
  };
  static constexpr std::size_t kSlots = 6U;
  struct Target
  {
    BodyVector velocity{};
    std::int64_t received_ns{0};
  };

  void work();
  bool plan_once();
  int claim() noexcept;
  void retire(int index) noexcept;
  bool install_rest(const std::array<double, kSwerveModuleCount> & angles,
    std::int64_t now_ns) noexcept;
  void block(std::int64_t now_ns) noexcept;

  Geometry geometry_;
  Limits limits_;
  GovernorOptions options_;
  TwistTiming timing_;
  std::array<Slot, kSlots> slots_{};
  std::thread worker_;
  std::atomic<bool> running_{false};
  // RT -> worker.
  std::atomic<int> plannable_{-1};
  std::atomic<std::int64_t> rt_now_ns_{0}, block_before_ns_{0};
  // Worker/ROS -> RT.
  std::atomic<std::int64_t> last_command_ns_{0};
  mutable std::mutex target_mutex_;
  Target target_{};
  std::atomic<std::uint64_t> next_id_{0};
  // Worker statistics.
  std::atomic<std::uint64_t> plans_{0}, infeasible_{0};
  std::atomic<std::int64_t> last_plan_ns_{0}, max_plan_ns_{0};
  // Worker-private retry memory.
  std::uint64_t failed_base_{0};
  BodyVector failed_target_{};
  std::int64_t failed_at_ns_{0};
  // RT-private.
  TwistExecutorState state_{};
  int active_{-1}, staged_{-1};
  bool rest_pending_{true}, resume_from_hold_{false};
  std::array<double, kSwerveModuleCount> rest_angles_{};
  PlanStop stop_{};
  std::int64_t stop_started_ns_{0};
};
}  // namespace ctrl_swerve::coordinated

#endif  // CTRL_SWERVE__TWIST_EXECUTOR_HPP_
