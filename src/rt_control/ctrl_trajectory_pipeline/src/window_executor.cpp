#include "ctrl_trajectory_pipeline/window_executor.hpp"
#include "ctrl_trajectory_pipeline/polynomial_window.hpp"
#include "ctrl_trajectory_pipeline/pipeline/spsc_ring.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ctrl_trajectory_pipeline
{
namespace
{
enum class Life : std::uint64_t { Free, Filling, Staged, Active, RetiringPending, RetiringActive };
constexpr std::uint64_t generation(std::uint64_t state) noexcept
{
  return state >> 16;
}
constexpr Life life(std::uint64_t state) noexcept
{
  return static_cast<Life>(state & 255);
}
constexpr bool retired(std::uint64_t state) noexcept
{
  return life(state) == Life::RetiringPending || life(state) == Life::RetiringActive;
}
constexpr std::uint64_t tagged(
  std::uint64_t id, Life value, WindowEventReason reason = WindowEventReason::None) noexcept
{
  return (id << 16) | (static_cast<std::uint64_t>(reason) << 8) | static_cast<std::uint64_t>(value);
}
std::size_t added(std::size_t a, std::size_t b)
{
  if (b > std::numeric_limits<std::size_t>::max() - a) {
    throw std::invalid_argument("Window storage overflow");
  }
  return a + b;
}
std::size_t array_bytes(std::size_t count, std::size_t width)
{
  if (count > std::numeric_limits<std::size_t>::max() / width) {
    throw std::invalid_argument("Window storage overflow");
  }
  return count * width;
}
std::size_t state_bytes(const JointState & state)
{
  return array_bytes(
    added(
      added(state.positions.capacity(), state.velocities.capacity()),
      state.accelerations.capacity()),
    sizeof(double));
}
bool complete(const JointState & state, std::size_t joints)
{
  for (const auto * values : {&state.positions, &state.velocities, &state.accelerations}) {
    if (values->size() != joints || !std::all_of(values->begin(), values->end(), [](double value) {
          return std::isfinite(value);
        })) {
      return false;
    }
  }
  return true;
}
std::int64_t absolute_time(std::int64_t origin, double relative)
{
  const long double delta = std::round(static_cast<long double>(relative) * 1'000'000'000.L);
  if (
    origin < 0 || !std::isfinite(relative) || relative < 0 || delta < 0 ||
    delta > static_cast<long double>(std::numeric_limits<std::int64_t>::max() - origin)) {
    throw std::invalid_argument("Window time overflow");
  }
  return origin + static_cast<std::int64_t>(delta);
}
void copy(const JointState & state, ci::StateView out) noexcept
{
  for (std::size_t j = 0; j < out.joints; ++j) {
    out.positions[j] = state.positions[j];
    out.velocities[j] = state.velocities[j];
    out.accelerations[j] = state.accelerations[j];
  }
}
}  // namespace

struct WindowExecutor::Impl
{
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
  static_assert(std::atomic<unsigned>::is_always_lock_free);
  static_assert(std::atomic<int>::is_always_lock_free);
  struct Data
  {
    WindowStageRequest request;
    std::unique_ptr<PolynomialWindow> window;
    JointState scratch;
    std::uint64_t epoch{};
    std::size_t bytes{};
    std::int64_t first_ns{}, end_ns{}, origin_ns{}, duration_ns{};
    bool terminal_seen{};  // RT owner only.
    explicit Data(WindowStageRequest value, std::size_t joints)
    : request(std::move(value)),
      scratch{std::vector<double>(joints), std::vector<double>(joints), std::vector<double>(joints)}
    {
    }
    ci::StateView view() noexcept
    {
      return {
        scratch.positions.data(), scratch.velocities.data(), scratch.accelerations.data(),
        scratch.positions.size()};
    }
  };
  struct Slot
  {
    std::atomic<std::uint64_t> state{0}, request_id{0}, cancelled{0}, worker_ack{0}, rt_ack{0};
    std::atomic<unsigned> readers{0};
    std::atomic<bool> error{false};
    std::unique_ptr<Data> data;  // Assigned/released only by the non-RT ingress owner.
  };
  // A failed pin never dereferences data. Generation-tagged state prevents reuse
  // between the first state read and pin from turning into an ABA/UAF access.
  struct Pin
  {
    Slot * slot{};
    Pin(Slot & candidate, std::uint64_t expected) noexcept
    {
      candidate.readers.fetch_add(1);
      if (candidate.state.load() == expected) {
        slot = &candidate;
      } else {
        candidate.readers.fetch_sub(1);
      }
    }
    ~Pin()
    {
      if (slot) {
        slot->readers.fetch_sub(1);
      }
    }
    explicit operator bool() const noexcept { return slot != nullptr; }
  };

  WindowExecutorConfiguration config;
  std::array<Slot, 3> slots;
  trajectory_pipeline::SpscRing<WindowEvent> events;
  std::atomic<std::uint64_t> session{0}, epoch{0}, active_request{0};
  std::atomic<int> active{-1};
  std::atomic<std::size_t> retained{0};
  std::uint64_t next_generation{};  // Non-RT ingress owner only.
  std::int64_t previous_time{};     // RT owner only.
  bool saw_time{}, fault{};         // RT owner only.

  explicit Impl(WindowExecutorConfiguration value) : config(value), events(value.event_capacity)
  {
    if (
      !config.joints || !config.window_capacity || !config.window_high_water ||
      !config.discard_budget || !std::isfinite(config.max_window_seconds) ||
      config.max_window_seconds <= 0 || config.max_window_seconds > .001 || config.prefill_ns < 0 ||
      !config.max_retained_bytes || config.reserve_ns < 0) {
      throw std::invalid_argument("Invalid window executor configuration");
    }
    PolynomialWindow::estimated_storage_bytes(window_config(0, 0));
    const auto fixed = added(sizeof(Impl), array_bytes(events.capacity(), sizeof(WindowEvent)));
    if (fixed > config.max_retained_bytes) {
      throw std::invalid_argument("Fixed executor storage exceeds budget");
    }
    retained.store(fixed);
  }
  double fill_seconds(bool stream) const noexcept
  {
    // Keep the reaction reserve after one further reserve-sized update interval.
    // The caller supplies reserve_ns from its allowed update period.
    return std::max(
      static_cast<double>(config.prefill_ns) * 1e-9,
      stream ? 2 * static_cast<double>(config.reserve_ns) * 1e-9 : 0.);
  }
  PolynomialWindowConfiguration window_config(
    std::int64_t origin, double first, bool stream = false) const noexcept
  {
    return {
      config.joints,
      config.window_capacity,
      config.window_high_water,
      config.discard_budget,
      config.max_window_seconds,
      first,
      origin,
      fill_seconds(stream)};
  }
  bool retire(Slot & slot, std::uint64_t expected, WindowEventReason reason) noexcept
  {
    if (life(expected) != Life::Staged && life(expected) != Life::Active) {
      return false;
    }
    const auto replacement = tagged(
      generation(expected),
      life(expected) == Life::Active ? Life::RetiringActive : Life::RetiringPending, reason);
    return slot.state.compare_exchange_strong(expected, replacement);
  }
  void acknowledge_retirements() noexcept
  {
    for (auto & slot : slots) {
      const auto state = slot.state.load();
      if (!retired(state) || slot.rt_ack.load() == generation(state)) {
        continue;
      }
      // This RT owner has not acknowledged this generation yet, so reclaim
      // cannot release data while its fixed-size terminal event is assembled.
      const auto & request = slot.data->request;
      const auto reason = static_cast<WindowEventReason>((state >> 8) & 255);
      const bool was_active = life(state) == Life::RetiringActive;
      const auto kind = reason == WindowEventReason::ExplicitCancel ? WindowEventKind::Cancelled
                        : was_active                                ? WindowEventKind::Retired
                                                                    : WindowEventKind::Rejected;
      if (!events.push({kind, reason, request.request_id, request.session_id, was_active})) {
        fault = true;  // Retain the unreported terminal until the consumer drains space.
        continue;
      }
      slot.rt_ack.store(generation(state));
    }
  }
  void retire_all(WindowEventReason reason) noexcept
  {
    active.store(-1);
    active_request.store(0);
    for (auto & slot : slots) {
      retire(slot, slot.state.load(), reason);
    }
    acknowledge_retirements();
  }
  void process_cancellations() noexcept
  {
    for (std::size_t i = 0; i < slots.size(); ++i) {
      auto & slot = slots[i];
      const auto state = slot.state.load();
      if (
        (life(state) != Life::Staged && life(state) != Life::Active) ||
        slot.cancelled.load() != generation(state)) {
        continue;
      }
      if (retire(slot, state, WindowEventReason::ExplicitCancel) && life(state) == Life::Active) {
        active.store(-1);
        active_request.store(0);
      }
    }
  }
  WindowTakeResult current_result(WindowTakeStatus status, bool switched = false) const noexcept
  {
    const auto index = active.load();
    if (index < 0) {
      return {status, 0, session.load(), 0, nullptr, switched};
    }
    const auto & data = *slots[static_cast<std::size_t>(index)].data;
    const auto & request = data.request;
    return {
      status,
      request.request_id,
      request.session_id,
      data.origin_ns,
      request.context.get(),
      switched,
      data.window ? data.window->ready_until_seconds() : 0.,
      data.window ? data.window->admitted_until_seconds() : 0.};
  }
  bool candidate_ready(Data & data, std::int64_t now, bool & failed) noexcept
  {
    if (data.window && data.window->source_failed()) {
      failed = true;
      return false;
    }
    if (!data.request.start_on_commit && now < data.first_ns) {
      return false;
    }
    if (!data.window) {
      copy(data.request.stationary, data.view());
      return true;
    }
    const double source_time =
      data.request.start_on_commit ? 0. : static_cast<double>(now - data.request.origin_ns) * 1e-9;
    const auto status = data.window->take_seconds(source_time, data.view());
    if (status == WindowPlayback::AfterEnd && now == data.end_ns) {
      return data.window->copy_final(data.view());
    }
    if (status != WindowPlayback::Sample) {
      failed = status == WindowPlayback::NumericalFailure ||
               status == WindowPlayback::WorkerError || status == WindowPlayback::InvalidOutput ||
               status == WindowPlayback::InvalidTime || status == WindowPlayback::ClockBackward;
      return false;
    }
    const double target = std::min(
      data.window->duration(),
      source_time + fill_seconds(static_cast<bool>(data.request.admitted_stream)));
    const double roundoff = 8 * std::numeric_limits<double>::epsilon() * std::max(1., target);
    return data.window->ready_until_seconds() + roundoff >= target;
  }
};

WindowExecutor::WindowExecutor(const WindowExecutorConfiguration & configuration)
: impl_(std::make_unique<Impl>(configuration))
{
}
WindowExecutor::~WindowExecutor() = default;

WindowStageReceipt WindowExecutor::stage(WindowStageRequest request)
{
  auto & s = *impl_;
  const auto id = request.request_id;
  reclaim();
  const auto session = s.session.load();
  const auto epoch = s.epoch.load();
  if (!request.session_id || request.session_id != session) {
    return {WindowStageCode::WrongSession, id};
  }
  if (
    !id || request.origin_ns < 0 || request.commit_deadline_ns < 0 ||
    !std::isfinite(request.first_time_seconds) || request.first_time_seconds < 0 ||
    (request.start_on_commit &&
     (request.first_time_seconds != 0 || request.replacement != WindowReplacement::Whole)) ||
    (request.require_first_tick && (request.start_on_commit || request.first_time_seconds != 0 ||
                                    request.replacement != WindowReplacement::Whole)) ||
    (request.replacement == WindowReplacement::FullWindow &&
     (!request.base_request_id || request.earliest_changed_ns <= 0 ||
      request.commit_deadline_ns >= request.earliest_changed_ns)) ||
    s.next_generation == (std::numeric_limits<std::uint64_t>::max() >> 16)) {
    return {WindowStageCode::Invalid, id};
  }
  Impl::Slot * available = nullptr;
  for (auto & slot : s.slots) {
    if (slot.request_id.load() == id && life(slot.state.load()) != Life::Free) {
      return {WindowStageCode::Invalid, id};
    }
    if (life(slot.state.load()) == Life::Free) {
      available = &slot;
    }
  }
  if (!available) {
    return {WindowStageCode::Full, id};
  }
  try {
    if (request.trajectory && request.admitted_stream) return {WindowStageCode::Invalid, id};
    const bool curve =
      static_cast<bool>(request.trajectory) || static_cast<bool>(request.admitted_stream);
    const auto joints = request.trajectory        ? request.trajectory->joints()
                        : request.admitted_stream ? request.admitted_stream->joints()
                                                  : 0;
    const auto duration = request.trajectory        ? request.trajectory->duration()
                          : request.admitted_stream ? request.admitted_stream->duration()
                                                    : 0.;
    if (
      (curve && (joints != s.config.joints || duration <= 0)) ||
      (request.admitted_stream && request.admitted_stream->failed()) ||
      (!curve &&
       (!complete(request.stationary, s.config.joints) || request.first_time_seconds != 0))) {
      return {WindowStageCode::Invalid, id};
    }
    const auto first = absolute_time(request.origin_ns, request.first_time_seconds);
    const auto end = curve ? absolute_time(request.origin_ns, duration) : request.origin_ns;
    if (first > end || (!request.start_on_commit && request.commit_deadline_ns < first)) {
      return {WindowStageCode::Invalid, id};
    }
    const auto wc = s.window_config(
      request.origin_ns, request.first_time_seconds, static_cast<bool>(request.admitted_stream));
    auto charge = added(sizeof(Impl::Data), request.context_bytes);
    charge = added(charge, array_bytes(s.config.joints, 3 * sizeof(double)));
    charge = added(charge, state_bytes(request.stationary));
    if (curve) {
      charge = added(
        charge, request.trajectory
                  ? added(sizeof(ci::PreparedTrajectory), request.trajectory->storage_bytes())
                  : added(sizeof(AdmittedPointStream), request.admitted_stream->storage_bytes()));
      charge = added(
        charge, added(sizeof(PolynomialWindow), PolynomialWindow::estimated_storage_bytes(wc)));
    }
    const auto available_bytes = s.config.max_retained_bytes - s.retained.load();
    if (
      request.external_retained_bytes > available_bytes ||
      charge > available_bytes - request.external_retained_bytes) {
      return {WindowStageCode::BudgetExceeded, id};
    }
    auto data = std::make_unique<Impl::Data>(std::move(request), s.config.joints);
    data->epoch = epoch;
    data->first_ns = first;
    data->end_ns = end;
    data->origin_ns = data->request.origin_ns;
    data->duration_ns = end - data->origin_ns;
    if (curve) {
      data->window = data->request.trajectory
                       ? std::make_unique<PolynomialWindow>(wc, *data->request.trajectory)
                       : std::make_unique<PolynomialWindow>(wc, *data->request.admitted_stream);
    }
    data->bytes = added(
      added(sizeof(Impl::Data), data->request.context_bytes),
      added(state_bytes(data->scratch), state_bytes(data->request.stationary)));
    if (curve) {
      data->bytes = added(
        data->bytes,
        data->request.trajectory
          ? added(sizeof(ci::PreparedTrajectory), data->request.trajectory->storage_bytes())
          : added(sizeof(AdmittedPointStream), data->request.admitted_stream->storage_bytes()));
      data->bytes =
        added(data->bytes, added(sizeof(PolynomialWindow), data->window->storage_bytes()));
    }
    if (data->bytes > available_bytes - data->request.external_retained_bytes) {
      return {WindowStageCode::BudgetExceeded, id};
    }
    if (s.session.load() != session || s.epoch.load() != epoch) {
      return {WindowStageCode::WrongSession, id};
    }
    const auto token = ++s.next_generation;
    available->state.store(tagged(token, Life::Filling));
    available->data = std::move(data);
    available->error.store(false);
    available->cancelled.store(0);
    available->worker_ack.store(0);
    available->rt_ack.store(0);
    available->request_id.store(id);
    s.retained.fetch_add(available->data->bytes);
    available->state.store(tagged(token, Life::Staged));
    // Replacement only retires still-uncommitted candidates. An RT commit that
    // already won its CAS remains active and the new base is checked at take().
    for (auto & slot : s.slots) {
      if (&slot == available) {
        continue;
      }
      const auto old = slot.state.load();
      if (life(old) == Life::Staged) {
        s.retire(slot, old, WindowEventReason::Superseded);
      }
    }
    return {WindowStageCode::Staged, id};
  } catch (const std::bad_alloc &) {
    return {WindowStageCode::BudgetExceeded, id};
  } catch (const std::exception &) {
    return {WindowStageCode::Invalid, id};
  }
}

bool WindowExecutor::reduce_context_bytes(
  std::uint64_t request_id, const void * expected_context, std::size_t new_context_bytes) noexcept
{
  if (!request_id || !expected_context) {
    return false;
  }
  // Only this serialized ingress owner changes data ownership and accounting.
  // Worker/RT retirement can proceed; neither reads these mutable byte counts.
  for (auto & slot : impl_->slots) {
    if (!slot.data || slot.request_id.load() != request_id) {
      continue;
    }
    auto & data = *slot.data;
    auto & request = data.request;
    if (request.context.get() != expected_context || new_context_bytes > request.context_bytes) {
      return false;
    }
    const auto released = request.context_bytes - new_context_bytes;
    request.context_bytes = new_context_bytes;
    data.bytes -= released;
    impl_->retained.fetch_sub(released);
    return true;
  }
  return false;
}

bool WindowExecutor::cancel_request(std::uint64_t request_id) noexcept
{
  if (!request_id) {
    return false;
  }
  for (auto & slot : impl_->slots) {
    auto state = slot.state.load();
    if (
      (life(state) == Life::Staged || life(state) == Life::Active) &&
      slot.request_id.load() == request_id) {
      // A pending cancel competes with RT commit on the same state CAS. It must
      // not become an active command after cancellation won the arbitration.
      if (life(state) == Life::Staged) {
        const auto old = state;
        if (impl_->retire(slot, state, WindowEventReason::ExplicitCancel)) {
          return true;
        }
        state = slot.state.load();
        if (generation(state) != generation(old) || life(state) != Life::Active) {
          return false;
        }
      }
      slot.cancelled.store(generation(state));
      return true;
    }
  }
  return false;
}

trajectory_pipeline::WorkReport WindowExecutor::step(
  trajectory_pipeline::WorkBudget budget) noexcept
{
  auto & s = *impl_;
  trajectory_pipeline::WorkReport total;
  const int active = s.active.load();
  std::array<std::size_t, 3> order{0, 1, 2};
  if (active >= 0) {
    std::swap(order[0], order[static_cast<std::size_t>(active)]);
  }
  // Snapshot the bounded producer set for this round. An active source must not
  // consume the entire round while a replacement waits for its start deadline.
  std::array<bool, 3> producers{};
  std::size_t remaining_producers = 0;
  for (const auto index : order) {
    const auto state = life(s.slots[index].state.load());
    producers[index] = state == Life::Staged || state == Life::Active;
    remaining_producers += producers[index] ? 1U : 0U;
  }
  for (const auto index : order) {
    const auto allowance =
      producers[index] ? budget.remaining(total.samples, total.credits).share(remaining_producers--)
                       : trajectory_pipeline::WorkBudget{};
    auto & slot = s.slots[index];
    const auto state = slot.state.load();
    if (retired(state)) {
      slot.worker_ack.store(generation(state));
      continue;
    }
    if (life(state) != Life::Staged && life(state) != Life::Active) {
      continue;
    }
    {
      Impl::Pin pin(slot, state);
      if (!pin) {
        continue;
      }
      auto & data = *slot.data;
      if (data.window && allowance.samples && allowance.work_units) {
        const auto report = data.window->step(allowance);
        total.samples += report.samples;
        total.credits += report.credits;
        total.errors += report.errors;
        total.retired += report.retired;
        if (report.errors) {
          slot.error.store(true);
        }
      }
    }
    const auto after = slot.state.load();
    if (retired(after) && generation(after) == generation(state)) {
      slot.worker_ack.store(generation(after));
    }
  }
  return total;
}

WindowTakeResult WindowExecutor::take(std::int64_t now, ci::StateView out) noexcept
{
  auto & s = *impl_;
  const auto previous_time = s.previous_time;
  const bool had_previous_time = s.saw_time;
  if (
    out.joints != s.config.joints || !out.positions || !out.velocities || !out.accelerations ||
    now < 0 || (s.saw_time && now < s.previous_time)) {
    s.fault = true;
    return s.current_result(WindowTakeStatus::Fault);
  }
  s.previous_time = now;
  s.saw_time = true;
  s.process_cancellations();
  s.acknowledge_retirements();
  if (s.fault) {
    return s.current_result(WindowTakeStatus::Fault);
  }
  int candidate = -1;
  std::uint64_t newest = 0;
  for (std::size_t i = 0; i < s.slots.size(); ++i) {
    const auto state = s.slots[i].state.load();
    if (life(state) == Life::Staged && generation(state) > newest) {
      newest = generation(state);
      candidate = static_cast<int>(i);
    }
  }
  bool switched = false;
  if (candidate >= 0) {
    auto & slot = s.slots[static_cast<std::size_t>(candidate)];
    auto state = slot.state.load();
    if (life(state) == Life::Staged) {
      Impl::Pin pin(slot, state);
      if (pin) {
        auto & data = *slot.data;
        const auto & request = data.request;
        WindowEventReason rejection = WindowEventReason::None;
        if (request.session_id != s.session.load() || data.epoch != s.epoch.load()) {
          rejection = WindowEventReason::SessionMismatch;
        } else if (request.base_request_id != s.active_request.load()) {
          rejection = WindowEventReason::BaseMismatch;
        } else if (
          now > request.commit_deadline_ns ||
          (!request.start_on_commit && data.window && now > data.end_ns) ||
          (request.replacement == WindowReplacement::FullWindow &&
           now >= request.earliest_changed_ns)) {
          rejection = WindowEventReason::DeadlineMissed;
        } else if (slot.error.load() || (data.window && data.window->source_failed())) {
          rejection = WindowEventReason::WorkerFailure;
        }
        bool failed = false;
        if (rejection != WindowEventReason::None) {
          s.retire(slot, state, rejection);
        } else if (
          request.require_first_tick && had_previous_time && previous_time >= request.origin_ns) {
          s.retire(slot, state, WindowEventReason::DeadlineMissed);
        } else if (s.candidate_ready(data, now, failed)) {
          // Reserve enough event capacity before making an irreversible switch.
          const auto needed = s.active.load() < 0 ? 1u : 2u;
          if (
            request.start_on_commit &&
            now > std::numeric_limits<std::int64_t>::max() - data.duration_ns) {
            s.retire(slot, state, WindowEventReason::DeadlineMissed);
          } else if (s.events.capacity() - s.events.producer_size() < needed) {
            s.fault = true;
          } else if (slot.state.compare_exchange_strong(
                       state, tagged(generation(state), Life::Active))) {
            if (request.start_on_commit) {
              data.origin_ns = now;
              data.first_ns = now;
              data.end_ns = now + data.duration_ns;
            }
            const auto old = s.active.exchange(candidate);
            s.active_request.store(request.request_id);
            if (old >= 0) {
              auto & previous = s.slots[static_cast<std::size_t>(old)];
              s.retire(previous, previous.state.load(), WindowEventReason::Superseded);
            }
            s.events.push(
              {WindowEventKind::Committed, WindowEventReason::None, request.request_id,
               request.session_id, true});
            switched = true;
          }
        } else if (failed) {
          s.retire(slot, state, WindowEventReason::WorkerFailure);
        } else if (request.require_first_tick && now >= request.origin_ns) {
          s.retire(slot, state, WindowEventReason::DeadlineMissed);
        }
      }
    }
  }
  s.acknowledge_retirements();
  if (s.fault) {
    return s.current_result(WindowTakeStatus::Fault, switched);
  }
  const auto active = s.active.load();
  if (active < 0) {
    return s.current_result(candidate >= 0 ? WindowTakeStatus::Waiting : WindowTakeStatus::Empty);
  }
  auto & data = *s.slots[static_cast<std::size_t>(active)].data;
  if (!data.window) {
    copy(data.request.stationary, out);
    const auto status = data.terminal_seen ? WindowTakeStatus::Holding : WindowTakeStatus::Terminal;
    data.terminal_seen = true;
    return s.current_result(status, switched);
  }
  const double source_time = static_cast<double>(now - data.origin_ns) * 1e-9;
  const double reserve_target = std::min(
    data.window->duration(), source_time + static_cast<double>(s.config.reserve_ns) * 1e-9);
  const double roundoff =
    8 * std::numeric_limits<double>::epsilon() * std::max(1., std::abs(reserve_target));
  if (
    data.window->source_failed() ||
    (data.request.admitted_stream &&
     data.window->ready_until_seconds() + roundoff < reserve_target)) {
    s.fault = true;
    return s.current_result(WindowTakeStatus::Fault, switched);
  }
  const auto status = data.window->take_seconds(source_time, out);
  if (
    status == WindowPlayback::AfterEnd ||
    (status == WindowPlayback::Sample && now >= data.end_ns)) {
    if (!data.window->copy_final(out)) {
      s.fault = true;
      return s.current_result(WindowTakeStatus::Fault, switched);
    }
    const auto result = data.terminal_seen ? WindowTakeStatus::Holding : WindowTakeStatus::Terminal;
    data.terminal_seen = true;
    return s.current_result(result, switched);
  }
  if (status == WindowPlayback::Sample) {
    return s.current_result(WindowTakeStatus::Sample, switched);
  }
  if (status == WindowPlayback::Waiting) {
    return s.current_result(WindowTakeStatus::Waiting, switched);
  }
  s.fault = true;
  return s.current_result(WindowTakeStatus::Fault, switched);
}

void WindowExecutor::cancel() noexcept
{
  auto & s = *impl_;
  s.epoch.fetch_add(1);
  s.retire_all(WindowEventReason::Reset);
}
void WindowExecutor::reset_session(std::uint64_t session_id) noexcept
{
  auto & s = *impl_;
  s.epoch.fetch_add(1);
  s.session.store(session_id);
  s.saw_time = false;
  s.fault = false;
  s.retire_all(WindowEventReason::Reset);
}
bool WindowExecutor::try_event(WindowEvent & event) noexcept
{
  const auto * value = impl_->events.front();
  if (!value) {
    return false;
  }
  event = *value;
  impl_->events.pop();
  return true;
}
std::size_t WindowExecutor::reclaim() noexcept
{
  std::size_t count = 0;
  for (auto & slot : impl_->slots) {
    const auto state = slot.state.load();
    if (
      !retired(state) || slot.worker_ack.load() != generation(state) ||
      slot.rt_ack.load() != generation(state) || slot.readers.load() != 0) {
      continue;
    }
    const auto bytes = slot.data->bytes;
    slot.data.reset();
    slot.request_id.store(0);
    impl_->retained.fetch_sub(bytes);
    slot.state.store(0);
    ++count;
  }
  return count;
}
std::size_t WindowExecutor::retained_bytes() const noexcept
{
  return impl_->retained.load();
}
std::uint64_t WindowExecutor::session_id() const noexcept
{
  return impl_->session.load();
}
std::uint64_t WindowExecutor::active_request_id() const noexcept
{
  return impl_->active_request.load();
}
}  // namespace ctrl_trajectory_pipeline
