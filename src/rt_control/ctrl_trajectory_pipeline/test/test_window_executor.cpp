#include "ctrl_trajectory_pipeline/window_executor.hpp"
#include "pipeline/allocation_probe.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <limits>
#include <thread>

namespace cp = ctrl_trajectory_pipeline;
namespace ci = ctrl_trajectory_interpolation;
#define CHECK(value)                                                                          \
  do {                                                                                        \
    if (!(value)) throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #value); \
  } while (false)
constexpr std::int64_t ms = 1'000'000;
cp::WindowExecutorConfiguration configuration()
{
  return {2, 8192, 32, 8, .001, 2 * ms, 32 * 1024 * 1024, 1024};
}
std::shared_ptr<const ci::PreparedTrajectory> curve(double offset = 0, double duration = .2)
{
  ci::PointTrajectory input{2, {0, duration}, {}, {}, {}};
  for (double t : input.times) {
    input.positions.insert(input.positions.end(), {offset + t * t * t, offset + 2 * t * t * t});
    input.velocities.insert(input.velocities.end(), {3 * t * t, 6 * t * t});
  }
  return std::make_shared<const ci::PreparedTrajectory>(
    ci::PreparedTrajectory::cubic(input, duration, {2, 8, 8, 8}));
}
cp::WindowStageRequest request(std::uint64_t id, std::uint64_t base = 0, std::uint64_t session = 1)
{
  cp::WindowStageRequest value;
  value.request_id = id;
  value.session_id = session;
  value.base_request_id = base;
  value.origin_ns = 0;
  value.commit_deadline_ns = 100 * ms;
  value.trajectory = curve();
  return value;
}
struct Output
{
  double q[2]{}, v[2]{}, a[2]{};
  ci::StateView view() { return {q, v, a, 2}; }
};
void drain(cp::WindowExecutor & manager)
{
  cp::WindowEvent event;
  while (manager.try_event(event)) {
  }
}
void start(cp::WindowExecutor & manager, Output & out)
{
  manager.reset_session(1);
  CHECK(manager.stage(request(1)).code == cp::WindowStageCode::Staged);
  manager.step({32, 64});
  const auto first = manager.take(0, out.view());
  CHECK(first.status == cp::WindowTakeStatus::Sample && first.switched && first.request_id == 1);
  drain(manager);
}
void non_grid_and_no_allocation()
{
  cp::WindowExecutor manager(configuration());
  const auto fixed_bytes = manager.retained_bytes();
  manager.reset_session(1);
  auto input = request(1);
  input.origin_ns = 1'700'000'000'000'000'123LL;
  input.commit_deadline_ns = input.origin_ns + 10 * ms;
  const auto origin = input.origin_ns;
  CHECK(manager.stage(std::move(input)).code == cp::WindowStageCode::Staged);
  Output out;
  bool good = true;
  allocations = releases = 0;
  audited = true;
  for (std::int64_t i = 0; i <= 200; ++i) {
    const auto report = manager.step({4, 8});
    if (report.samples > 4 || report.credits > 8) {
      good = false;
    }
    const auto now = origin + i * 999'999;
    const auto status = manager.take(now, out.view());
    const double t = static_cast<double>(now - origin) * 1e-9;
    if (
      status.status != cp::WindowTakeStatus::Sample || std::abs(out.q[1] - 2 * t * t * t) > 1e-12 ||
      std::abs(out.v[0] - 3 * t * t) > 1e-12 || std::abs(out.a[0] - 6 * t) > 1e-12) {
      good = false;
    }
  }
  manager.step({4, 8});
  if (manager.take(origin + 200 * ms, out.view()).status != cp::WindowTakeStatus::Terminal) {
    good = false;
  }
  if (manager.take(origin + 201 * ms, out.view()).status != cp::WindowTakeStatus::Holding) {
    good = false;
  }
  manager.cancel();
  manager.step({0, 0});
  audited = false;
  CHECK(good && allocations == 0 && releases == 0);
  CHECK(manager.reclaim() == 1 && manager.retained_bytes() == fixed_bytes);
}
void failures_preserve_active()
{
  cp::WindowExecutor manager(configuration());
  Output out;
  start(manager, out);
  auto candidate = request(2, 1);
  candidate.commit_deadline_ns = ms;
  CHECK(manager.stage(candidate).code == cp::WindowStageCode::Staged);
  auto state = manager.take(2 * ms, out.view());
  CHECK(state.request_id == 1 && state.status == cp::WindowTakeStatus::Sample);
  cp::WindowEvent event;
  CHECK(
    manager.try_event(event) && event.request_id == 2 &&
    event.kind == cp::WindowEventKind::Rejected &&
    event.reason == cp::WindowEventReason::DeadlineMissed);
  manager.step({32, 64});
  CHECK(manager.reclaim() == 1);
  candidate = request(3, 99);
  CHECK(manager.stage(candidate).code == cp::WindowStageCode::Staged);
  manager.step({32, 64});
  state = manager.take(3 * ms, out.view());
  CHECK(state.request_id == 1 && state.status == cp::WindowTakeStatus::Sample);
  CHECK(manager.try_event(event) && event.reason == cp::WindowEventReason::BaseMismatch);
  manager.step({0, 0});
  CHECK(manager.reclaim() == 1);
  CHECK(manager.stage(request(4, 1, 2)).code == cp::WindowStageCode::WrongSession);
  candidate = request(5, 1);
  candidate.replacement = cp::WindowReplacement::FullWindow;
  candidate.earliest_changed_ns = 50 * ms;
  candidate.commit_deadline_ns = 40 * ms;
  candidate.first_time_seconds = .003;
  CHECK(manager.stage(candidate).code == cp::WindowStageCode::Staged);
  manager.step({32, 64});
  state = manager.take(4 * ms, out.view());
  CHECK(state.switched && state.request_id == 5 && state.status == cp::WindowTakeStatus::Sample);
  CHECK(std::abs(out.q[0] - .004 * .004 * .004) < 1e-12);
}
void latest_candidate_cancel_and_restart()
{
  cp::WindowExecutor manager(configuration());
  Output out;
  start(manager, out);
  CHECK(manager.stage(request(2, 1)).code == cp::WindowStageCode::Staged);
  CHECK(manager.stage(request(3, 1)).code == cp::WindowStageCode::Staged);
  CHECK(manager.stage(request(4, 1)).code == cp::WindowStageCode::Full);
  manager.step({64, 128});
  CHECK(manager.take(ms, out.view()).request_id == 3);
  cp::WindowEvent event;
  bool superseded_pending = false;
  while (manager.try_event(event)) {
    if (
      event.request_id == 2 && event.kind == cp::WindowEventKind::Rejected &&
      event.reason == cp::WindowEventReason::Superseded) {
      superseded_pending = true;
    }
  }
  CHECK(superseded_pending);
  manager.step({0, 0});
  CHECK(manager.reclaim() == 2);
  CHECK(manager.stage(request(4, 3)).code == cp::WindowStageCode::Staged);
  CHECK(manager.cancel_request(4));
  CHECK(manager.take(2 * ms, out.view()).request_id == 3);
  CHECK(
    manager.try_event(event) && event.kind == cp::WindowEventKind::Cancelled &&
    event.request_id == 4 && !event.was_active);
  manager.step({0, 0});
  CHECK(manager.reclaim() == 1);
  CHECK(manager.cancel_request(3));
  CHECK(manager.take(3 * ms, out.view()).status == cp::WindowTakeStatus::Empty);
  CHECK(
    manager.try_event(event) && event.kind == cp::WindowEventKind::Cancelled && event.was_active);
  manager.reset_session(2);
  CHECK(manager.stage(request(5, 0, 1)).code == cp::WindowStageCode::WrongSession);
  CHECK(manager.stage(request(6, 0, 2)).code == cp::WindowStageCode::Staged);
  manager.step({32, 64});
  CHECK(manager.take(0, out.view()).request_id == 6);  // A new epoch permits a restarted clock.
  CHECK(manager.take(-1, out.view()).status == cp::WindowTakeStatus::Fault);
}
void stationary_lifetime_and_budget()
{
  cp::WindowExecutor manager(configuration());
  manager.reset_session(1);
  Output out;
  auto context = std::make_shared<const int>(42);
  std::weak_ptr<const int> weak = context;
  cp::WindowStageRequest single;
  single.request_id = 1;
  single.session_id = 1;
  single.origin_ns = 123;
  single.commit_deadline_ns = ms;
  single.context = context;
  single.context_bytes = sizeof(int);
  single.stationary = {{.1, .2}, {0, 0}, {0, 0}};
  CHECK(manager.stage(std::move(single)).code == cp::WindowStageCode::Staged);
  context.reset();
  CHECK(manager.take(100, out.view()).status == cp::WindowTakeStatus::Waiting);
  const auto terminal = manager.take(124, out.view());
  CHECK(
    terminal.status == cp::WindowTakeStatus::Terminal &&
    *static_cast<const int *>(terminal.context) == 42);
  CHECK(out.q[0] == .1 && manager.take(125, out.view()).status == cp::WindowTakeStatus::Holding);
  manager.cancel();
  CHECK(
    manager.reclaim() == 0 &&
    !weak.expired());  // RT ack alone does not release worker-visible storage.
  manager.step({0, 0});
  CHECK(manager.reclaim() == 1 && weak.expired());

  cp::WindowExecutor probe(configuration());
  probe.reset_session(1);
  CHECK(probe.stage(request(1)).code == cp::WindowStageCode::Staged);
  auto c = configuration();
  c.max_retained_bytes = probe.retained_bytes();
  cp::WindowExecutor limited(c);
  limited.reset_session(1);
  CHECK(limited.stage(request(1)).code == cp::WindowStageCode::Staged);
  CHECK(limited.stage(request(2)).code == cp::WindowStageCode::BudgetExceeded);
  limited.step({32, 64});
  CHECK(limited.take(0, out.view()).request_id == 1);
}
void active_has_worker_priority()
{
  auto c = configuration();
  c.window_high_water = 4;
  c.prefill_ns = ms;
  cp::WindowExecutor manager(c);
  manager.reset_session(1);
  Output out;
  CHECK(manager.stage(request(1)).code == cp::WindowStageCode::Staged);
  manager.step({2, 3});
  CHECK(manager.take(0, out.view()).request_id == 1);
  CHECK(manager.take(ms, out.view()).request_id == 1);
  CHECK(manager.stage(request(2, 1)).code == cp::WindowStageCode::Staged);
  const auto report = manager.step({1, 1});
  CHECK(report.samples == 1 && report.credits == 1);
  // One credit extends active coverage to 3 ms; it must not be spent on candidate lookup.
  const auto value = manager.take(2 * ms + 123, out.view());
  CHECK(value.request_id == 1 && value.status == cp::WindowTakeStatus::Sample);
}
void external_preparation_budget()
{
  // Measure the real charge, then leave exactly enough room for an active curve
  // and its replacement. External preparation storage must use that same budget.
  cp::WindowExecutor probe(configuration());
  probe.reset_session(1);
  const auto fixed = probe.retained_bytes();
  CHECK(probe.stage(request(1)).code == cp::WindowStageCode::Staged);
  const auto curve_charge = probe.retained_bytes() - fixed;
  auto config = configuration();
  config.max_retained_bytes = fixed + 2 * curve_charge;
  cp::WindowExecutor manager(config);
  Output out;
  start(manager, out);
  const auto retained = manager.retained_bytes();
  const auto available = config.max_retained_bytes - retained;
  CHECK(available == curve_charge);
  auto candidate = request(2, 1);
  std::int64_t now = 0;
  for (const auto external :
       {std::size_t{1}, available, available + 1, std::numeric_limits<std::size_t>::max()}) {
    candidate.external_retained_bytes = external;
    allocations = releases = 0;
    audited = true;
    const auto receipt = manager.stage(candidate);
    audited = false;
    CHECK(receipt.code == cp::WindowStageCode::BudgetExceeded);
    CHECK(allocations == 0 && releases == 0 && manager.retained_bytes() == retained);
    now += ms;
    const auto current = manager.take(now, out.view());
    CHECK(
      current.status == cp::WindowTakeStatus::Sample && current.request_id == 1 &&
      !current.switched);
    const double t = static_cast<double>(now) * 1e-9;
    CHECK(std::abs(out.q[0] - t * t * t) < 1e-12);
    cp::WindowEvent event;
    CHECK(!manager.try_event(event));
  }
  // Releasing the external reservation admits the exact same candidate. Rejected
  // attempts must neither consume its identity nor retire the active trajectory.
  candidate.external_retained_bytes = 0;
  CHECK(manager.stage(candidate).code == cp::WindowStageCode::Staged);
  CHECK(manager.retained_bytes() == config.max_retained_bytes);
  manager.step({64, 128});
  const auto replacement = manager.take(now + ms, out.view());
  CHECK(
    replacement.status == cp::WindowTakeStatus::Sample && replacement.request_id == 2 &&
    replacement.switched);
}
void released_context_budget_and_source_lifetime()
{
  cp::WindowExecutor probe(configuration());
  probe.reset_session(1);
  const auto fixed = probe.retained_bytes();
  CHECK(probe.stage(request(1)).code == cp::WindowStageCode::Staged);
  const auto curve_charge = probe.retained_bytes() - fixed;
  constexpr std::size_t temporary_bytes = 4096, kept_bytes = sizeof(int) + 32;
  auto config = configuration();
  config.max_retained_bytes = fixed + 2 * curve_charge + kept_bytes;
  cp::WindowExecutor manager(config);
  manager.reset_session(1);
  auto context = std::make_shared<const int>(42);
  std::weak_ptr<const int> weak_context = context;
  auto first = request(1);
  std::weak_ptr<const ci::PreparedTrajectory> weak_source = first.trajectory;
  first.context = context;
  first.context_bytes = temporary_bytes + kept_bytes;
  CHECK(manager.stage(std::move(first)).code == cp::WindowStageCode::Staged);
  manager.step({32, 64});
  Output out;
  CHECK(manager.take(0, out.view()).request_id == 1);
  drain(manager);
  CHECK(manager.stage(request(2, 1)).code == cp::WindowStageCode::BudgetExceeded);
  const auto before = manager.retained_bytes();
  int wrong_context = 0;
  CHECK(!manager.reduce_context_bytes(1, nullptr, 0));
  CHECK(!manager.reduce_context_bytes(99, context.get(), 0));
  CHECK(!manager.reduce_context_bytes(1, &wrong_context, 0));
  CHECK(!manager.reduce_context_bytes(1, context.get(), temporary_bytes + kept_bytes + 1));
  CHECK(manager.retained_bytes() == before);
  CHECK(manager.reduce_context_bytes(1, context.get(), kept_bytes));
  CHECK(manager.reduce_context_bytes(1, context.get(), kept_bytes));
  CHECK(manager.retained_bytes() == before - temporary_bytes);
  CHECK(!manager.reduce_context_bytes(1, context.get(), kept_bytes + 1));
  auto candidate = request(2, 1);
  candidate.external_retained_bytes = 1;
  CHECK(manager.stage(candidate).code == cp::WindowStageCode::BudgetExceeded);
  candidate.external_retained_bytes = 0;
  CHECK(manager.stage(std::move(candidate)).code == cp::WindowStageCode::Staged);
  CHECK(manager.retained_bytes() == config.max_retained_bytes);
  allocations = releases = 0;
  audited = true;
  const auto still_active = manager.take(ms, out.view());
  audited = false;
  CHECK(still_active.request_id == 1 && still_active.status == cp::WindowTakeStatus::Sample);
  CHECK(allocations == 0 && releases == 0 && !weak_source.expired());
  CHECK(*static_cast<const int *>(still_active.context) == 42);
  manager.step({64, 128});
  CHECK(manager.take(2 * ms, out.view()).request_id == 2);
  // Retirement alone cannot free the borrowed coefficients. A reduction during
  // retirement must also be subtracted exactly once when the worker acknowledges.
  CHECK(manager.reclaim() == 0 && !weak_source.expired());
  CHECK(manager.reduce_context_bytes(1, context.get(), sizeof(int)));
  context.reset();
  CHECK(!weak_context.expired());
  manager.step({0, 0});
  drain(manager);
  CHECK(manager.reclaim() == 1 && weak_source.expired() && weak_context.expired());
  CHECK(manager.retained_bytes() == fixed + curve_charge);
  CHECK(!manager.reduce_context_bytes(1, &wrong_context, 0));
  manager.cancel();
  manager.step({0, 0});
  drain(manager);
  CHECK(manager.reclaim() == 1 && manager.retained_bytes() == fixed);
}
void zero_stamp_starts_on_commit()
{
  cp::WindowExecutor manager(configuration());
  manager.reset_session(1);
  Output out;
  auto input = request(1);
  input.start_on_commit = true;
  input.origin_ns = 100 * ms;
  input.commit_deadline_ns = 200 * ms;
  CHECK(manager.stage(input).code == cp::WindowStageCode::Staged);
  // The worker starts 50 ms after admission. No part of the relative curve has
  // executed, so commit must still produce q(0), v(0), a(0).
  manager.step({8, 16});
  auto state = manager.take(150 * ms + 123, out.view());
  CHECK(state.request_id == 1 && state.origin_ns == 150 * ms + 123);
  CHECK(out.q[0] == 0 && out.v[0] == 0 && out.a[0] == 0);
  manager.step({4, 8});
  state = manager.take(151 * ms + 246, out.view());
  const double t = .001000123;
  CHECK(state.origin_ns == 150 * ms + 123 && std::abs(out.q[0] - t * t * t) < 1e-15);
  cp::WindowStageRequest single;
  single.request_id = 2;
  single.session_id = 1;
  single.base_request_id = 1;
  single.start_on_commit = true;
  single.commit_deadline_ns = 300 * ms;
  single.stationary = {{.2, .3}, {0, 0}, {0, 0}};
  CHECK(manager.stage(std::move(single)).code == cp::WindowStageCode::Staged);
  state = manager.take(160 * ms, out.view());
  CHECK(
    state.status == cp::WindowTakeStatus::Terminal && state.origin_ns == 160 * ms &&
    out.q[0] == .2);
}
void scheduled_first_tick()
{
  for (const bool ready : {true, false}) {
    cp::WindowExecutor manager(configuration());
    Output out;
    start(manager, out);
    auto next = request(2, 1);
    next.origin_ns = 2 * ms + 500'123;
    next.commit_deadline_ns = next.origin_ns + 2 * ms;
    next.require_first_tick = true;
    next.trajectory = curve(.1);
    CHECK(manager.stage(next).code == cp::WindowStageCode::Staged);
    CHECK(manager.take(999'999, out.view()).request_id == 1);
    CHECK(manager.take(2 * ms, out.view()).request_id == 1);
    if (ready) {
      manager.step({64, 128});
    }
    const auto first = manager.take(3 * ms + 1, out.view());
    CHECK(first.request_id == (ready ? 2u : 1u));
    if (ready) {
      CHECK(first.switched && first.origin_ns == next.origin_ns);
      const double t = static_cast<double>(3 * ms + 1 - next.origin_ns) * 1e-9;
      CHECK(std::abs(out.q[0] - (.1 + t * t * t)) < 1e-14);
    } else {
      cp::WindowEvent event;
      CHECK(
        manager.try_event(event) && event.request_id == 2 &&
        event.reason == cp::WindowEventReason::DeadlineMissed);
      manager.step({64, 128});
      CHECK(
        manager.take(4 * ms, out.view()).request_id ==
        1);  // Too late even if prefill now completes.
    }
  }
  cp::WindowExecutor manager(configuration());
  Output out;
  start(manager, out);
  CHECK(manager.take(3 * ms, out.view()).request_id == 1);
  auto late = request(2, 1);
  late.require_first_tick = true;
  late.origin_ns = 2 * ms + 500'123;
  late.commit_deadline_ns = 5 * ms;
  CHECK(manager.stage(late).code == cp::WindowStageCode::Staged);
  manager.step({64, 128});
  CHECK(manager.take(4 * ms, out.view()).request_id == 1);
  cp::WindowEvent event;
  CHECK(manager.try_event(event) && event.reason == cp::WindowEventReason::DeadlineMissed);
}
struct Context
{
  std::uint64_t id;
  std::atomic<bool> * bad_release;
  ~Context()
  {
    if (audited) {
      bad_release->store(true);
    }
  }
};
void three_owner_stress()
{
  cp::WindowExecutor manager(configuration());
  manager.reset_session(1);
  const auto fixed = manager.retained_bytes();
  std::atomic<bool> stop_rt{false}, stop_worker{false}, failed{false}, bad_release{false};
  std::atomic<std::uint64_t> desired_session{1};
  std::thread worker([&] {
    allocations = releases = 0;
    audited = true;
    while (!stop_worker.load()) {
      const auto report = manager.step({8, 16});
      if (report.samples > 8 || report.credits > 16) {
        failed = true;
      }
      std::this_thread::yield();
    }
    manager.step({0, 0});
    audited = false;
    if (allocations || releases) {
      failed = true;
    }
  });
  std::thread rt([&] {
    Output out;
    allocations = releases = 0;
    audited = true;
    while (!stop_rt.load()) {
      const auto wanted = desired_session.load();
      if (manager.session_id() != wanted) {
        manager.reset_session(wanted);
      }
      const auto result = manager.take(123, out.view());
      if (result.status == cp::WindowTakeStatus::Fault) {
        failed = true;
      }
      if (result.context) {
        const auto * context = static_cast<const Context *>(result.context);
        if (context->id != result.request_id) {
          failed = true;
        }
      }
      std::this_thread::yield();
    }
    manager.cancel();
    audited = false;
    if (allocations || releases) {
      failed = true;
    }
  });
  for (std::uint64_t id = 1; id <= 150; ++id) {
    if (id == 75) {
      desired_session = 2;
    }
    bool accepted = false;
    for (int attempt = 0; attempt < 10000 && !accepted; ++attempt) {
      drain(manager);
      manager.reclaim();
      auto input = request(id, manager.active_request_id(), manager.session_id());
      input.context = std::make_shared<const Context>(Context{id, &bad_release});
      input.context_bytes = sizeof(Context) + 4096;
      const auto * identity = input.context.get();
      const auto receipt = manager.stage(std::move(input));
      accepted = receipt.code == cp::WindowStageCode::Staged;
      if (accepted && !manager.reduce_context_bytes(id, identity, sizeof(Context))) {
        failed = true;
      }
      if (
        receipt.code == cp::WindowStageCode::Invalid ||
        receipt.code == cp::WindowStageCode::BudgetExceeded) {
        failed = true;
        break;
      }
      std::this_thread::yield();
    }
    if (!accepted) {
      failed = true;
    }
    if (id % 3 == 0) {
      manager.cancel_request(id);
    }
  }
  stop_rt = true;
  rt.join();
  stop_worker = true;
  worker.join();
  drain(manager);
  manager.reclaim();
  CHECK(!failed && !bad_release && manager.retained_bytes() == fixed);
}
void small_prefill_and_shared_replacement_budget()
{
  auto config = configuration();
  config.prefill_ns = 16 * ms;
  config.window_high_water = config.window_capacity;
  cp::WindowExecutor manager(config);
  manager.reset_session(1);
  auto first = request(1);
  first.start_on_commit = true;
  first.trajectory = curve(0, 3);
  CHECK(manager.stage(std::move(first)).code == cp::WindowStageCode::Staged);
  Output out;
  CHECK(manager.step({8, 32}).samples == 8);
  CHECK(manager.take(0, out.view()).status == cp::WindowTakeStatus::Waiting);
  CHECK(manager.step({8, 32}).samples == 8);
  const auto begun = manager.take(ms, out.view());
  CHECK(begun.status == cp::WindowTakeStatus::Sample && begun.switched);
  CHECK(begun.ready_until_seconds < .128 && begun.ready_until_seconds + 1e-12 >= .016);

  auto replacement = request(2, 1);
  replacement.start_on_commit = true;
  replacement.trajectory = curve(0, 3);
  CHECK(manager.stage(std::move(replacement)).code == cp::WindowStageCode::Staged);
  bool switched = false;
  for (std::int64_t tick = 2; tick <= 10 && !switched; ++tick) {
    const auto report = manager.step({8, 32});
    CHECK(report.samples <= 8 && report.credits <= 32 && !report.errors);
    const auto output = manager.take(tick * ms, out.view());
    CHECK(output.status == cp::WindowTakeStatus::Sample);
    switched = output.switched && output.request_id == 2;
  }
  CHECK(switched);
  manager.cancel();
  manager.step({0, 0});
  drain(manager);
  CHECK(manager.reclaim() == 2);
}
int main()
{
  try {
    non_grid_and_no_allocation();
    failures_preserve_active();
    latest_candidate_cancel_and_restart();
    stationary_lifetime_and_budget();
    external_preparation_budget();
    released_context_budget_and_source_lifetime();
    active_has_worker_priority();
    zero_stamp_starts_on_commit();
    scheduled_first_tick();
    three_owner_stress();
    small_prefill_and_shared_replacement_budget();
    std::cout << "PASS: three slots, real time, candidate replacement, deadlines, cancellation, "
                 "epochs, budgets and allocation-free owners\n";
  } catch (const std::exception & error) {
    audited = false;
    std::cerr << error.what() << '\n';
    return 1;
  }
}
