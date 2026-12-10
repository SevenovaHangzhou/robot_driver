#pragma once
#include "algorithms.hpp"
#include "spsc_ring.hpp"
#include <algorithm>
#include <mutex>

namespace trajectory_pipeline
{
struct PipelineConfiguration
{
  std::uint64_t sample_period_ns{};
  std::size_t input_capacity{};
  std::size_t playback_capacity{storage_block_points};
  std::size_t playback_high_water{};
  // Accepted prepared tasks only; transport buffers/temporary preparation and
  // allocator overhead must be budgeted separately by the upstream adapter.
  std::size_t max_retained_task_bytes{};
};

// Three stages: serialized ingress -> one compute worker -> one player.
// They may share a thread for synchronous scheduling, but a stage must never
// have two simultaneous callers. submit/reclaim/cancel/close are non-RT only.
template <std::size_t Axes>
class Pipeline
{
public:
  using Output = Sample<Axes>;
  using Prepared = PreparedTrajectory<Axes>;
  explicit Pipeline(PipelineConfiguration configuration)
  : config_(checked(configuration)),
    received_(config_.input_capacity),
    ready_(config_.playback_capacity),
    retired_(config_.input_capacity)
  {
  }
  ~Pipeline()
  {
    // All callers must have stopped before destruction.
    while (const auto * task = received_.front()) {
      delete task->algorithm;
      received_.pop();
    }
    while (const auto * task = retired_.front()) {
      delete task->algorithm;
      retired_.pop();
    }
  }
  Pipeline(const Pipeline &) = delete;
  Pipeline & operator=(const Pipeline &) = delete;

  // Only success transfers ownership. A refused task remains available for
  // retry or destruction by the non-RT caller. Concurrent interfaces serialize
  // here before reaching the SPSC input queue.
  Receipt submit(std::unique_ptr<Prepared> & algorithm, std::uint64_t origin_ns)
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    reclaim_locked();
    if (closed_) return {Admission::closed, 0};
    if (!algorithm) return {Admission::invalid_task, 0};
    const auto duration = algorithm->duration_ns();
    const auto bytes = algorithm->retained_bytes();
    const auto period = config_.sample_period_ns;
    if (!duration || !bytes || duration > UINT64_MAX - period || last_generation_ == UINT64_MAX)
      return {Admission::invalid_task, 0};
    const auto final_offset = ((duration + period - 1) / period) * period;
    if (origin_ns > UINT64_MAX - final_offset) return {Admission::invalid_task, 0};
    if (
      last_generation_ > cancelled_through_.load(std::memory_order_acquire) &&
      origin_ns <= last_end_ns_)
      return {Admission::time_overlap, 0};
    if (received_.full()) return {Admission::full, 0};
    if (bytes > config_.max_retained_task_bytes - retained_bytes_)
      return {Admission::memory_budget, 0};
    const Task task{algorithm.get(), last_generation_ + 1, origin_ns, duration, bytes};
    // Serialization and the single consumer guarantee capacity cannot shrink.
    received_.push(task);
    algorithm.release();
    retained_bytes_ += bytes;
    last_generation_ = task.generation;
    last_end_ns_ = origin_ns + final_offset;
    return {Admission::accepted, task.generation};
  }

  // A control signal independent of queue occupancy. It cancels only generations
  // which already exist, not future submissions from another input.
  void cancel_through(std::uint64_t generation)
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    const auto next = std::min(generation, last_generation_);
    if (next > cancelled_through_.load(std::memory_order_relaxed))
      cancelled_through_.store(next, std::memory_order_release);
  }
  void close()
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    closed_ = true;
    cancelled_through_.store(last_generation_, std::memory_order_release);
  }
  std::size_t reclaim()
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    return reclaim_locked();
  }
  std::size_t retained_bytes()
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    return retained_bytes_;
  }

  WorkReport step(WorkBudget budget) noexcept
  {
    WorkReport report;
    const auto samples = budget.sample_limit(ready_.producer_size());
    while (report.credits < budget.work_units && report.samples < budget.samples) {
      if (!active_) {
        active_ = received_.front();
        if (!active_) break;
        next_offset_ = 0;
        finished_ = false;
        ++report.credits;
        continue;
      }
      if (finished_ || active_->generation <= cancelled_through_.load(std::memory_order_acquire)) {
        // Never delete an algorithm on this path, including in synchronous mode.
        if (!retired_.push(*active_)) break;
        received_.pop();
        active_ = nullptr;
        ++report.retired;
        ++report.credits;
        continue;
      }
      // Occupancy throttles new samples, not completion/cancellation retirement.
      if (report.samples >= samples || ready_.producer_size() >= config_.playback_high_water) break;
      Output output;
      const auto result =
        active_->algorithm->advance(std::min(next_offset_, active_->duration_ns), output);
      ++report.credits;
      if (result == AlgorithmStep::progress) continue;
      // The algorithm owns only q/v/a; identity and timing come from the core.
      output.generation = active_->generation;
      output.due_ns = active_->origin_ns + next_offset_;
      output.algorithm_error = result == AlgorithmStep::error || !finite(output);
      output.final = next_offset_ >= active_->duration_ns || output.algorithm_error;
      ready_.push(output);
      prepared_until_.store(output.due_ns, std::memory_order_release);
      if (output.algorithm_error)
        ++report.errors;
      else
        ++report.samples;
      finished_ = output.final;
      if (!finished_) next_offset_ += config_.sample_period_ns;
    }
    return report;
  }

  // Consumer-side visibility for initial prefill/status; no locks or ownership
  // release. The controller adapter must define its own start and stop policy.
  std::size_t ready_count() const noexcept { return ready_.consumer_size(); }
  std::uint64_t prepared_until() const noexcept
  {
    return prepared_until_.load(std::memory_order_acquire);
  }
  Playback take(
    std::uint64_t now_ns, std::uint64_t allowed_lateness_ns, std::size_t discard_budget,
    Output & output) noexcept
  {
    std::size_t discarded = 0;
    bool saw_cancelled = false;
    while (discarded <= discard_budget) {
      const auto * value = ready_.front();
      if (!value) return saw_cancelled ? Playback::cancelled : Playback::empty;
      if (value->generation <= cancelled_through_.load(std::memory_order_acquire)) {
        if (discarded == discard_budget) return Playback::discard_budget_exhausted;
        ready_.pop();
        ++discarded;
        saw_cancelled = true;
        continue;
      }
      if (value->due_ns > now_ns) return Playback::waiting;
      if (value->algorithm_error) {
        ready_.pop();
        return Playback::algorithm_error;
      }
      if (now_ns - value->due_ns > allowed_lateness_ns) return Playback::late;
      output = *value;
      ready_.pop();
      return Playback::sample;
    }
    return Playback::discard_budget_exhausted;
  }

private:
  struct Task
  {
    Prepared * algorithm{};
    std::uint64_t generation{}, origin_ns{}, duration_ns{};
    std::size_t bytes{};
  };
  static PipelineConfiguration checked(PipelineConfiguration c)
  {
    if (
      !c.sample_period_ns || !c.input_capacity || !c.playback_capacity || !c.playback_high_water ||
      c.playback_high_water > c.playback_capacity || !c.max_retained_task_bytes)
      throw std::invalid_argument("invalid pipeline configuration");
    return c;
  }
  std::size_t reclaim_locked()
  {
    std::size_t count = 0;
    while (const auto * task = retired_.front()) {
      retained_bytes_ -= task->bytes;
      delete task->algorithm;
      retired_.pop();
      ++count;
    }
    return count;
  }
  const PipelineConfiguration config_;
  SpscRing<Task> received_;
  SpscRing<Output> ready_;
  SpscRing<Task> retired_;
  std::mutex ingress_mutex_;
  std::size_t retained_bytes_{};
  std::uint64_t last_generation_{}, last_end_ns_{};
  bool closed_{};
  std::atomic<std::uint64_t> cancelled_through_{0}, prepared_until_{0};
  const Task * active_{};
  std::uint64_t next_offset_{};
  bool finished_{};
};
}  // namespace trajectory_pipeline
