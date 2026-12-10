#include "ctrl_rolling_trajectory/rolling_queued_source.hpp"
#include "ctrl_trajectory_pipeline/polynomial_window.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ctrl_rolling_trajectory
{
namespace ci = ctrl_trajectory_interpolation;
namespace cp = ctrl_trajectory_pipeline;
namespace tp = trajectory_pipeline;
namespace
{
enum class SlotLife { Empty, Candidate, Committed, Retiring };
constexpr std::size_t slot_count = 4;
struct Payload
{
  std::uint64_t epoch{}, generation{}, source_begin{}, source_end{};
  ci::PreparedTrajectory curve;
  std::unique_ptr<cp::PolynomialWindow> windows;
  std::atomic<bool> error{false};
};
struct Slot
{
  std::unique_ptr<Payload> payload;
  std::atomic<SlotLife> life{SlotLife::Empty};
  std::atomic<bool> rt_retired{false}, producer_retired{false};
};
bool selectable(const Slot & slot) noexcept
{
  const auto life = slot.life.load(std::memory_order_acquire);
  return life == SlotLife::Committed ||
         (life == SlotLife::Retiring && !slot.rt_retired.load(std::memory_order_acquire));
}
QueuedSourceStatus status(const Payload & payload) noexcept
{
  QueuedSourceStatus result;
  result.exists = true;
  result.epoch = payload.epoch;
  result.generation = payload.generation;
  result.source_until_ns = payload.source_end;
  result.worker_done = payload.windows->worker_done();
  result.error = payload.error.load(std::memory_order_acquire);
  if (result.worker_done) {
    result.ready_until_ns = payload.source_end;
  } else {
    // Until the last window, advertise only integer nanoseconds actually covered.
    // Rounding upward could claim that a not-yet-published window is ready.
    const auto relative =
      std::floor(static_cast<long double>(payload.windows->ready_until_seconds()) * 1e9L);
    const auto maximum = payload.source_end - payload.source_begin;
    const auto offset = relative >= static_cast<long double>(maximum)
                          ? maximum
                          : static_cast<std::uint64_t>(std::max(0.L, relative));
    result.ready_until_ns = payload.source_begin + offset;
  }
  return result;
}
}  // namespace

struct RollingQueuedSource::Impl
{
  explicit Impl(QueuedSourceConfiguration c) : config(c)
  {
    cp::PolynomialWindow::estimated_storage_bytes(
      {kAxisCount, c.capacity, c.high_water, c.discard_budget, .001, 0, 0});
  }
  QueuedSourceConfiguration config;
  std::array<Slot, slot_count> slots;
  std::atomic<int> candidate{-1}, latest{-1}, active{-1};
  // Admission-owner values; RT has its own session key below.
  std::uint64_t last_epoch{}, last_generation{};
  std::uint64_t rt_epoch{};
};
RollingQueuedSource::RollingQueuedSource(QueuedSourceConfiguration configuration)
: impl_(std::make_unique<Impl>(configuration))
{
}
RollingQueuedSource::~RollingQueuedSource() = default;

bool RollingQueuedSource::prepareCandidate(
  std::uint64_t epoch, const TrajectoryImage & image, std::uint64_t first_execution_ns)
{
  auto & p = *impl_;
  if (
    p.candidate.load(std::memory_order_relaxed) >= 0 || epoch == 0 || image.generation == 0 ||
    epoch < p.last_epoch || (epoch == p.last_epoch && image.generation <= p.last_generation) ||
    image.point_count < 2 || image.point_count > image.points.size()) {
    return false;
  }
  const auto begin = image.points[0].time_ns;
  const auto end = image.points[image.point_count - 1].time_ns;
  if (
    begin > first_execution_ns || first_execution_ns >= end ||
    end > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
    return false;
  }
  collect();
  int available = -1;
  for (std::size_t i = 0; i < slot_count; ++i) {
    if (p.slots[i].life.load(std::memory_order_acquire) == SlotLife::Empty) {
      available = static_cast<int>(i);
      break;
    }
  }
  if (available < 0) {
    return false;
  }
  try {
    ci::PointTrajectory input{kAxisCount, {}, {}, {}, {}};
    input.times.reserve(image.point_count);
    input.positions.reserve(image.point_count * kAxisCount);
    input.velocities.reserve(image.point_count * kAxisCount);
    double maximum_interval = 0;
    for (std::size_t i = 0; i < image.point_count; ++i) {
      const auto & point = image.points[i];
      if (i > 0 && point.time_ns <= image.points[i - 1].time_ns) {
        return false;
      }
      input.times.push_back(static_cast<double>(point.time_ns - begin) * 1e-9);
      if (i > 0) {
        maximum_interval = std::max(maximum_interval, input.times[i] - input.times[i - 1]);
      }
      input.positions.insert(input.positions.end(), point.positions.begin(), point.positions.end());
      input.velocities.insert(
        input.velocities.end(), point.velocities.begin(), point.velocities.end());
    }
    auto prepared = std::make_unique<Payload>();
    prepared->epoch = epoch;
    prepared->generation = image.generation;
    prepared->source_begin = begin;
    prepared->source_end = end;
    prepared->curve =
      ci::PreparedTrajectory::cubic(input, maximum_interval, {kAxisCount, image.point_count, 0, 0});
    prepared->windows = std::make_unique<cp::PolynomialWindow>(
      cp::PolynomialWindowConfiguration{
        kAxisCount, p.config.capacity, p.config.high_water, p.config.discard_budget, .001,
        static_cast<double>(first_execution_ns - begin) * 1e-9, static_cast<std::int64_t>(begin)},
      prepared->curve);
    auto & slot = p.slots[static_cast<std::size_t>(available)];
    slot.payload = std::move(prepared);
    slot.rt_retired.store(false, std::memory_order_relaxed);
    slot.producer_retired.store(false, std::memory_order_relaxed);
    slot.life.store(SlotLife::Candidate, std::memory_order_release);
    p.candidate.store(available, std::memory_order_release);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}
QueuedSourceStatus RollingQueuedSource::candidateStatus() const noexcept
{
  const auto candidate = impl_->candidate.load(std::memory_order_relaxed);
  return candidate < 0 ? QueuedSourceStatus{}
                       : status(*impl_->slots[static_cast<std::size_t>(candidate)].payload);
}
bool RollingQueuedSource::commitCandidate() noexcept
{
  auto & p = *impl_;
  const auto candidate = p.candidate.load(std::memory_order_relaxed);
  if (candidate < 0) {
    return false;
  }
  auto & slot = p.slots[static_cast<std::size_t>(candidate)];
  const auto & value = *slot.payload;
  if (
    value.error.load(std::memory_order_acquire) ||
    value.windows->ready_until_seconds() <= value.windows->first_time_seconds()) {
    return false;
  }
  slot.life.store(SlotLife::Committed, std::memory_order_release);
  p.latest.store(candidate, std::memory_order_release);
  p.candidate.store(-1, std::memory_order_release);
  p.last_epoch = value.epoch;
  p.last_generation = value.generation;
  return true;
}
void RollingQueuedSource::cancelCandidate() noexcept
{
  const auto candidate = impl_->candidate.exchange(-1, std::memory_order_acq_rel);
  if (candidate < 0) {
    return;
  }
  auto & slot = impl_->slots[static_cast<std::size_t>(candidate)];
  // Candidates are never selectable by RT, so no RT observation is needed here.
  slot.rt_retired.store(true, std::memory_order_release);
  slot.life.store(SlotLife::Retiring, std::memory_order_release);
}
void RollingQueuedSource::collect() noexcept
{
  auto & p = *impl_;
  const auto newest = p.latest.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < slot_count; ++i) {
    auto & slot = p.slots[i];
    auto life = slot.life.load(std::memory_order_acquire);
    if (life == SlotLife::Committed && static_cast<int>(i) != newest) {
      slot.life.store(SlotLife::Retiring, std::memory_order_release);
      life = SlotLife::Retiring;
    }
    if (
      life == SlotLife::Retiring && slot.rt_retired.load(std::memory_order_acquire) &&
      slot.producer_retired.load(std::memory_order_acquire)) {
      slot.payload.reset();
      slot.rt_retired.store(false, std::memory_order_relaxed);
      slot.producer_retired.store(false, std::memory_order_relaxed);
      slot.life.store(SlotLife::Empty, std::memory_order_release);
    }
  }
}
void RollingQueuedSource::retireAll(bool rt_quiescent) noexcept
{
  auto & p = *impl_;
  p.candidate.store(-1, std::memory_order_release);
  p.latest.store(-1, std::memory_order_release);
  for (auto & slot : p.slots) {
    if (slot.life.load(std::memory_order_acquire) != SlotLife::Empty) {
      slot.life.store(SlotLife::Retiring, std::memory_order_release);
      if (rt_quiescent) {
        slot.rt_retired.store(true, std::memory_order_release);
      }
    }
  }
}
tp::WorkReport RollingQueuedSource::step(tp::WorkBudget budget) noexcept
{
  auto & p = *impl_;
  tp::WorkReport total;
  const std::array<int, 7> order{
    p.active.load(std::memory_order_acquire),
    p.candidate.load(std::memory_order_acquire),
    p.latest.load(std::memory_order_acquire),
    0,
    1,
    2,
    3};
  std::array<bool, slot_count> producers{};
  std::size_t remaining_producers = 0;
  for (std::size_t i = 0; i < slot_count; ++i) {
    const auto life = p.slots[i].life.load(std::memory_order_acquire);
    producers[i] =
      life != SlotLife::Empty &&
      !(life == SlotLife::Retiring && p.slots[i].rt_retired.load(std::memory_order_acquire));
    remaining_producers += producers[i] ? 1U : 0U;
  }
  std::array<bool, slot_count> visited{};
  for (const auto index : order) {
    if (index < 0 || total.credits >= budget.work_units) {
      continue;
    }
    const auto i = static_cast<std::size_t>(index);
    if (visited[i]) {
      continue;
    }
    visited[i] = true;
    const auto shares = remaining_producers;
    if (producers[i]) {
      --remaining_producers;
    }
    auto & slot = p.slots[i];
    const auto life = slot.life.load(std::memory_order_acquire);
    if (life == SlotLife::Empty) {
      continue;
    }
    if (life == SlotLife::Retiring && slot.rt_retired.load(std::memory_order_acquire)) {
      if (!slot.producer_retired.load(std::memory_order_relaxed)) {
        ++total.credits;
        ++total.retired;
        slot.producer_retired.store(true, std::memory_order_release);
      }
      continue;  // No payload access after releasing the producer acknowledgement.
    }
    if (!producers[i] || total.samples == budget.samples) {
      continue;
    }
    auto & payload = *slot.payload;
    // Reserve a share for replacements while the active source fills its buffer;
    // their short commit lead must not wait for that source to reach high water.
    const auto report =
      payload.windows->step(budget.remaining(total.samples, total.credits).share(shares));
    if (report.errors) {
      payload.error.store(true, std::memory_order_release);
    }
    total.credits += report.credits;
    total.samples += report.samples;
    total.errors += report.errors;
  }
  return total;
}
void RollingQueuedSource::setRtSession(std::uint64_t epoch) noexcept
{
  auto & p = *impl_;
  if (p.rt_epoch != epoch) {
    p.rt_epoch = epoch;
    p.active.store(-1, std::memory_order_release);
  }
}
void RollingQueuedSource::endRtCycle() noexcept
{
  auto & p = *impl_;
  const auto active = p.active.load(std::memory_order_relaxed);
  for (std::size_t i = 0; i < slot_count; ++i) {
    auto & slot = p.slots[i];
    if (
      static_cast<int>(i) != active &&
      slot.life.load(std::memory_order_acquire) == SlotLife::Retiring) {
      slot.rt_retired.store(true, std::memory_order_release);
    }
  }
}
QueuedSourceStatus RollingQueuedSource::activeStatus() const noexcept
{
  const auto index = impl_->active.load(std::memory_order_relaxed);
  return index < 0 ? QueuedSourceStatus{}
                   : status(*impl_->slots[static_cast<std::size_t>(index)].payload);
}
bool RollingQueuedSource::sample(
  void * context, const TrajectoryImage & image, std::uint64_t time_ns,
  MonotonicTrajectoryCursor & cursor, JointPoint & desired) noexcept
{
  if (
    context == nullptr ||
    time_ns > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
    return false;
  }
  auto & p = *static_cast<RollingQueuedSource *>(context)->impl_;
  if (p.rt_epoch == 0) {
    return false;
  }
  for (std::size_t i = 0; i < slot_count; ++i) {
    auto & slot = p.slots[i];
    if (!selectable(slot)) {
      continue;
    }
    auto & payload = *slot.payload;
    if (payload.epoch != p.rt_epoch || payload.generation != image.generation) {
      continue;
    }
    JointPoint point;
    std::array<double, kAxisCount> acceleration;
    if (
      payload.windows->take_at_ns(
        static_cast<std::int64_t>(time_ns),
        {point.positions.data(), point.velocities.data(), acceleration.data(), kAxisCount}) !=
      cp::WindowPlayback::Sample) {
      return false;
    }
    point.time_ns = time_ns;
    desired = point;
    cursor = {0, image.generation, time_ns, true};
    p.active.store(static_cast<int>(i), std::memory_order_release);
    return true;
  }
  return false;
}
}  // namespace ctrl_rolling_trajectory
