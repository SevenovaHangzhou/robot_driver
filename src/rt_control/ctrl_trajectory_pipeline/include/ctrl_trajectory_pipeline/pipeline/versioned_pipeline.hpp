#pragma once
#include "pipeline.hpp"
#include <array>

namespace trajectory_pipeline
{
enum class UpdateKind { whole, suffix };
enum class StageCode {
  staged,
  busy,
  invalid,
  stale_session,
  stale_base,
  late,
  off_grid,
  outside_source,
  memory_budget,
  stopped
};
enum class SwitchEvent {
  armed,
  switched,
  rejected_late,
  rejected_base,
  rejected_curve,
  cancelled,
  clock_fault,
  playback_fault
};
struct VersionRequest
{
  std::uint64_t session{}, request{}, base_version{}, switch_ns{};
  UpdateKind kind{UpdateKind::whole};
};
struct VersionReceipt
{
  StageCode code{StageCode::invalid};
  std::uint64_t version{};
  explicit operator bool() const noexcept { return code == StageCode::staged; }
};
struct VersionEvent
{
  SwitchEvent kind{};
  std::uint64_t request{}, version{}, tick{};
};
struct VersionConfiguration
{
  PipelineConfiguration pipeline;
  std::uint64_t session{}, commit_lead_ns{};
  std::size_t prefill_samples{};
};
struct VersionView
{
  std::uint64_t session{}, version{}, origin_ns{}, source_until{}, ready_until{};
  std::uint64_t pending_version{}, switch_ns{}, switches{};
  bool complete{}, armed{};
};

// Experimental fixed-grid executor: one serialized non-RT ingress/reclaimer,
// one compute caller and one RT playback caller. Each call has exactly one owner.
// A slot is freed only after RT retires it AND the worker acknowledges retirement.
// Curve preparation, admission and splice checks happen BEFORE stage().
template <std::size_t Axes>
class VersionedPipeline
{
  enum class Life { empty, staged, armed, active, retiring, retired };
  struct Slot
  {
    explicit Slot(PipelineConfiguration config) : pipeline(config) {}
    Pipeline<Axes> pipeline;
    VersionRequest request;
    std::uint64_t version{}, end{}, bytes{};
    std::size_t prefill{};
    std::atomic<bool> error{false}, prefilled{false};
  };

public:
  explicit VersionedPipeline(VersionConfiguration configuration) : config_(configuration)
  {
    if (
      !config_.session || !config_.commit_lead_ns || !config_.prefill_samples ||
      config_.prefill_samples > config_.pipeline.playback_high_water)
      throw std::invalid_argument("invalid versioned playback configuration");
    // Validate configuration without allocating/discarding an extra playback ring.
    if (
      !config_.pipeline.sample_period_ns || !config_.pipeline.input_capacity ||
      !config_.pipeline.playback_capacity ||
      config_.pipeline.playback_high_water > config_.pipeline.playback_capacity ||
      !config_.pipeline.max_retained_task_bytes)
      throw std::invalid_argument("invalid pipeline configuration");
    for (auto & state : life_) state.store(Life::empty);
  }
  // Destruction requires all three callers to have stopped.
  VersionedPipeline(const VersionedPipeline &) = delete;
  VersionedPipeline & operator=(const VersionedPipeline &) = delete;

  VersionReceipt stage(std::unique_ptr<PreparedTrajectory<Axes>> & curve, VersionRequest request)
  {
    reclaim();
    if (stopped_.load(std::memory_order_acquire)) return {StageCode::stopped, 0};
    if (request.session != config_.session) return {StageCode::stale_session, 0};
    const auto base = active_version_.load(std::memory_order_acquire);
    if (request.base_version != base) return {StageCode::stale_base, 0};
    if (
      !curve || !request.request || !curve->duration_ns() || !curve->retained_bytes() ||
      next_version_ == UINT64_MAX)
      return {StageCode::invalid, 0};
    const auto now = now_.load(std::memory_order_acquire);
    if (request.switch_ns <= now || request.switch_ns - now < config_.commit_lead_ns)
      return {StageCode::late, 0};
    const auto period = config_.pipeline.sample_period_ns;
    if (request.switch_ns % period || curve->duration_ns() % period)
      return {StageCode::off_grid, 0};
    if (curve->duration_ns() > UINT64_MAX - request.switch_ns) return {StageCode::invalid, 0};
    int available = -1;
    std::uint64_t bytes = curve->retained_bytes();
    const Slot * active = nullptr;
    for (int i = 0; i < 2; ++i) {
      const auto life = life_[i].load(std::memory_order_acquire);
      if (life == Life::staged || life == Life::armed) return {StageCode::busy, 0};
      if (life == Life::empty)
        available = i;
      else {
        if (
          slots_[i]->bytes > config_.pipeline.max_retained_task_bytes ||
          bytes > config_.pipeline.max_retained_task_bytes - slots_[i]->bytes)
          return {StageCode::memory_budget, 0};
        bytes += slots_[i]->bytes;
        if (life == Life::active) active = slots_[i].get();
      }
    }
    if (available < 0) return {StageCode::busy, 0};
    if (bytes > config_.pipeline.max_retained_task_bytes) return {StageCode::memory_budget, 0};
    if (request.kind == UpdateKind::suffix) {
      if (!active || active->version != base || request.switch_ns > active->end)
        return {StageCode::outside_source, 0};
    } else if (base && !complete_.load(std::memory_order_acquire))
      return {StageCode::busy, 0};
    auto candidate = std::make_unique<Slot>(config_.pipeline);
    candidate->request = request;
    candidate->version = next_version_ + 1;
    candidate->end = request.switch_ns + curve->duration_ns();
    candidate->bytes = curve->retained_bytes();
    candidate->prefill = std::min(
      config_.prefill_samples, static_cast<std::size_t>(curve->duration_ns() / period + 1));
    if (!candidate->pipeline.submit(curve, request.switch_ns)) return {StageCode::invalid, 0};
    slots_[available] = std::move(candidate);
    ++next_version_;
    life_[available].store(Life::staged, std::memory_order_release);
    return {StageCode::staged, next_version_};
  }
  void cancel() noexcept { stopped_.store(true, std::memory_order_release); }
  void close() noexcept { cancel(); }
  std::size_t reclaim()
  {
    std::size_t count = 0;
    for (int i = 0; i < 2; ++i) {
      if (life_[i].load(std::memory_order_acquire) == Life::retired) {
        slots_[i].reset();
        life_[i].store(Life::empty, std::memory_order_release);
        ++count;
      }
    }
    return count;
  }
  bool poll_event(VersionEvent & event) noexcept
  {
    const auto * item = events_.front();
    if (!item) return false;
    event = *item;
    events_.pop();
    return true;
  }
  std::uint64_t active_version() const noexcept
  {
    return active_version_.load(std::memory_order_acquire);
  }
  std::uint64_t dropped_events() const noexcept
  {
    return dropped_events_.load(std::memory_order_relaxed);
  }

  WorkReport step(WorkBudget budget) noexcept
  {
    WorkReport total;
    const auto active = worker_active_.load(std::memory_order_acquire);
    const std::array<int, 2> order{active >= 0 ? active : 0, active >= 0 ? 1 - active : 1};
    std::array<bool, 2> producers{};
    std::size_t remaining_producers = 0;
    for (const int i : order) {
      const auto state = life_[i].load(std::memory_order_acquire);
      producers[i] = state == Life::staged || state == Life::armed || state == Life::active;
      remaining_producers += static_cast<std::size_t>(producers[i]);
    }
    for (const int i : order) {
      const auto shares = remaining_producers;
      if (producers[i]) --remaining_producers;
      const auto state = life_[i].load(std::memory_order_acquire);
      if (state == Life::retiring) {
        // No access to slots_[i] after publishing this acknowledgement.
        life_[i].store(Life::retired, std::memory_order_release);
        continue;
      }
      if (!producers[i] || (state != Life::staged && state != Life::armed && state != Life::active))
        continue;
      if (total.samples >= budget.samples || total.credits >= budget.work_units) continue;
      auto & slot = *slots_[i];
      const auto report =
        slot.pipeline.step(budget.remaining(total.samples, total.credits).share(shares));
      if (report.errors) slot.error.store(true, std::memory_order_release);
      if (
        !slot.error.load(std::memory_order_relaxed) && slot.pipeline.ready_count() >= slot.prefill)
        slot.prefilled.store(true, std::memory_order_release);
      total.samples += report.samples;
      total.credits += report.credits;
      total.retired += report.retired;
      total.errors += report.errors;
    }
    return total;
  }
  Playback take(std::uint64_t tick, Sample<Axes> & output) noexcept
  {
    const auto previous = now_.load(std::memory_order_relaxed);
    now_.store(tick, std::memory_order_release);
    if (stopped_.load(std::memory_order_acquire)) {
      retire_all(tick, SwitchEvent::cancelled);
      return Playback::cancelled;
    }
    if (
      tick % config_.pipeline.sample_period_ns ||
      (seen_tick_ && (tick <= previous || tick - previous != config_.pipeline.sample_period_ns))) {
      stopped_.store(true, std::memory_order_release);
      retire_all(tick, SwitchEvent::clock_fault);
      return Playback::late;
    }
    seen_tick_ = true;
    for (int i = 0; i < 2; ++i) {
      auto state = life_[i].load(std::memory_order_acquire);
      if (state != Life::staged && state != Life::armed) continue;
      auto & slot = *slots_[i];
      if (slot.error.load(std::memory_order_acquire)) {
        if (state == Life::armed) {
          stopped_ = true;
          retire_all(tick, SwitchEvent::playback_fault);
          return Playback::algorithm_error;
        }
        event(SwitchEvent::rejected_curve, slot, tick);
        life_[i].store(Life::retiring, std::memory_order_release);
        continue;
      }
      if (state == Life::staged) {
        if (slot.request.base_version != active_version_.load(std::memory_order_relaxed)) {
          event(SwitchEvent::rejected_base, slot, tick);
          life_[i].store(Life::retiring, std::memory_order_release);
          continue;
        }
        if (tick > slot.request.switch_ns - config_.commit_lead_ns) {
          event(SwitchEvent::rejected_late, slot, tick);
          life_[i].store(Life::retiring, std::memory_order_release);
          continue;
        }
        if (!slot.prefilled.load(std::memory_order_acquire)) continue;
        state = Life::armed;
        life_[i].store(state, std::memory_order_release);
        event(SwitchEvent::armed, slot, tick);
      }
      if (tick >= slot.request.switch_ns) {
        if (tick != slot.request.switch_ns) {
          stopped_ = true;
          retire_all(tick, SwitchEvent::clock_fault);
          return Playback::late;
        }
        if (rt_active_ >= 0) life_[rt_active_].store(Life::retiring, std::memory_order_release);
        rt_active_ = i;
        worker_active_.store(i, std::memory_order_release);
        life_[i].store(Life::active, std::memory_order_release);
        complete_.store(false, std::memory_order_release);
        active_version_.store(slot.version, std::memory_order_release);
        ++switches_;
        event(SwitchEvent::switched, slot, tick);
      }
    }
    if (rt_active_ < 0 || complete_.load(std::memory_order_relaxed)) return Playback::waiting;
    auto & slot = *slots_[rt_active_];
    const auto result = slot.pipeline.take(tick, 0, 0, output);
    if (result == Playback::sample) {
      output.generation = slot.version;
      if (output.final) complete_.store(true, std::memory_order_release);
    } else if (result != Playback::waiting) {
      stopped_ = true;
      retire_all(tick, SwitchEvent::playback_fault);
    }
    return result;
  }
  std::size_t ready_count() const noexcept
  {
    return rt_active_ < 0 ? 0 : slots_[rt_active_]->pipeline.ready_count();
  }
  // RT caller only. Publish this value through the caller's bounded snapshot.
  VersionView view() const noexcept
  {
    VersionView view;
    view.session = config_.session;
    view.switches = switches_;
    view.complete = complete_.load(std::memory_order_relaxed);
    if (rt_active_ >= 0) {
      const auto & slot = *slots_[rt_active_];
      view.version = slot.version;
      view.origin_ns = slot.request.switch_ns;
      view.source_until = slot.end;
      view.ready_until = slot.pipeline.prepared_until();
    }
    for (int i = 0; i < 2; ++i) {
      const auto state = life_[i].load(std::memory_order_acquire);
      if (state == Life::staged || state == Life::armed) {
        view.pending_version = slots_[i]->version;
        view.switch_ns = slots_[i]->request.switch_ns;
        view.armed = state == Life::armed;
      }
    }
    return view;
  }

private:
  void event(SwitchEvent kind, const Slot & slot, std::uint64_t tick) noexcept
  {
    if (!events_.push({kind, slot.request.request, slot.version, tick}))
      dropped_events_.fetch_add(1, std::memory_order_relaxed);
  }
  void retire_all(std::uint64_t tick, SwitchEvent reason) noexcept
  {
    for (int i = 0; i < 2; ++i) {
      const auto state = life_[i].load(std::memory_order_acquire);
      if (state == Life::staged || state == Life::armed || state == Life::active) {
        event(reason, *slots_[i], tick);
        life_[i].store(Life::retiring, std::memory_order_release);
      }
    }
    rt_active_ = -1;
    worker_active_.store(-1, std::memory_order_release);
    active_version_.store(0, std::memory_order_release);
    complete_.store(false, std::memory_order_release);
  }
  VersionConfiguration config_;
  std::array<std::unique_ptr<Slot>, 2> slots_;
  std::array<std::atomic<Life>, 2> life_;
  SpscRing<VersionEvent> events_{16};
  std::atomic<std::uint64_t> active_version_{0}, now_{0}, dropped_events_{0};
  std::atomic<bool> complete_{false}, stopped_{false};
  std::atomic<int> worker_active_{-1};
  std::uint64_t next_version_{}, switches_{};
  int rt_active_{-1};
  bool seen_tick_{};
};
}  // namespace trajectory_pipeline
