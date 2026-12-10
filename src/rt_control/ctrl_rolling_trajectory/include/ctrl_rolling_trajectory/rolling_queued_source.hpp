#ifndef CTRL_ROLLING_TRAJECTORY__ROLLING_QUEUED_SOURCE_HPP_
#define CTRL_ROLLING_TRAJECTORY__ROLLING_QUEUED_SOURCE_HPP_

#include "ctrl_rolling_trajectory/rolling_execution.hpp"
#include "ctrl_trajectory_pipeline/pipeline/trajectory_types.hpp"
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ctrl_rolling_trajectory
{
struct QueuedSourceConfiguration
{
  std::size_t capacity;
  std::size_t high_water;
  std::size_t discard_budget;
};
struct QueuedSourceStatus
{
  bool exists{};
  std::uint64_t epoch{}, generation{}, ready_until_ns{}, source_until_ns{};
  bool worker_done{}, error{};
};

// Four slots, with one serialized admission/reclaimer, one producer and one RT
// consumer. The producer can be the admission thread or the RT thread, but that
// choice is fixed while active. configure/destruction require every owner stopped.
class RollingQueuedSource
{
public:
  explicit RollingQueuedSource(QueuedSourceConfiguration);
  ~RollingQueuedSource();
  RollingQueuedSource(const RollingQueuedSource &) = delete;
  RollingQueuedSource & operator=(const RollingQueuedSource &) = delete;

  // Admission owner. An image must already have passed RollingBuffer admission.
  // false leaves the existing committed/candidate ownership unchanged.
  bool prepareCandidate(
    std::uint64_t epoch, const TrajectoryImage &, std::uint64_t first_execution_ns);
  QueuedSourceStatus candidateStatus() const noexcept;
  bool commitCandidate() noexcept;
  void cancelCandidate() noexcept;
  // After commitCandidate succeeds, publish the matching image to RollingExecution
  // BEFORE collect/prepareCandidate. This keeps the older publication readable
  // until the replacement has actually reached the execution exchange.
  void collect() noexcept;
  // Serialize with the other admission methods. Set rt_quiescent=true only after
  // update/sample have been excluded; the producer still must acknowledge retirement.
  void retireAll(bool rt_quiescent = false) noexcept;

  // Producer owner. Shared N/B budgets cover windows, original-segment lookup,
  // and retirement acknowledgements. Active source is serviced first.
  trajectory_pipeline::WorkReport step(trajectory_pipeline::WorkBudget) noexcept;

  // RT owner. Call endRtCycle after every update, including priming/holding/error
  // cycles that do not sample. No slot is destroyed until this owner has observed
  // retirement and the producer has subsequently stopped accessing that slot.
  void setRtSession(std::uint64_t epoch) noexcept;
  void endRtCycle() noexcept;
  QueuedSourceStatus activeStatus() const noexcept;
  static bool sample(
    void *, const TrajectoryImage &, std::uint64_t time_ns, MonotonicTrajectoryCursor &,
    JointPoint &) noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ctrl_rolling_trajectory
#endif
