#include "ctrl_trajectory_pipeline/pipeline/versioned_pipeline.hpp"
#include "ctrl_trajectory_pipeline/pipeline/async_worker.hpp"
#include "allocation_probe.hpp"
#include <chrono>
#include <iostream>
#include <thread>
#include <cstdlib>
using namespace trajectory_pipeline;
constexpr std::uint64_t ms = 1000000;
static int checks = 0;
#define CHECK(x)                             \
  do {                                       \
    ++checks;                                \
    if (!(x)) {                              \
      std::cerr << __LINE__ << ": " #x "\n"; \
      std::abort();                          \
    }                                        \
  } while (false)
struct Curve : PreparedTrajectory<1>
{
  std::uint64_t duration;
  double value;
  bool bad;
  Curve(std::uint64_t d, double q, bool error = false) : duration(d), value(q), bad(error) {}
  std::uint64_t duration_ns() const noexcept override { return duration; }
  std::size_t retained_bytes() const noexcept override { return sizeof(Curve); }
  AlgorithmStep advance(std::uint64_t, Sample<1> & out) noexcept override
  {
    out.q[0] = value;
    return bad ? AlgorithmStep::error : AlgorithmStep::sample;
  }
};
struct CountedCurve : Curve
{
  std::size_t & calls;
  CountedCurve(double q, std::size_t & count) : Curve(100 * ms, q), calls(count) {}
  AlgorithmStep advance(std::uint64_t offset, Sample<1> & out) noexcept override
  {
    ++calls;
    return Curve::advance(offset, out);
  }
};
std::unique_ptr<PreparedTrajectory<1>> curve(
  double value = 1, std::uint64_t duration = 100 * ms, bool bad = false)
{
  return std::make_unique<Curve>(duration, value, bad);
}
VersionConfiguration config()
{
  return {{ms, 2, 32, 16, 100000}, 42, 3 * ms, 8};
}
struct Fixture
{
  VersionedPipeline<1> p{config()};
  Sample<1> out;
  std::uint64_t tick = 0;
  Playback cycle(bool compute = true)
  {
    allocations = releases = 0;
    audited = true;
    if (compute) p.step({8, 32});
    auto r = p.take(tick, out);
    (void)p.view();
    audited = false;
    CHECK(allocations == 0 && releases == 0);
    tick += ms;
    return r;
  }
  void initial()
  {
    auto c = curve();
    CHECK(p.stage(c, {42, 1, 0, 20 * ms, UpdateKind::whole}));
    while (tick <= 20 * ms) cycle();
    CHECK(out.generation == 1);
  }
};
void successful_switch()
{
  Fixture f;
  f.initial();
  auto c = curve(2);
  auto r = f.p.stage(c, {42, 2, 1, 50 * ms, UpdateKind::suffix});
  CHECK(r && !c);
  while (f.tick <= 80 * ms) {
    const auto t = f.tick;
    CHECK(f.cycle() == Playback::sample);
    CHECK(f.out.generation == (t < 50 * ms ? 1U : 2U));
    CHECK(f.out.q[0] == (t < 50 * ms ? 1 : 2));
  }
  CHECK(f.p.view().source_until == 150 * ms);
  CHECK(f.p.view().origin_ns == 50 * ms);
  CHECK(f.p.view().switches == 2);
  CHECK(f.p.reclaim() == 1);
  auto c3 = curve(3);
  CHECK(f.p.stage(c3, {42, 3, 2, 100 * ms, UpdateKind::suffix}));
  while (f.tick <= 120 * ms) {
    const auto t = f.tick;
    CHECK(f.cycle() == Playback::sample);
    CHECK(f.out.generation == (t < 100 * ms ? 2U : 3U));
  }
  VersionEvent e;
  int switched = 0, armed = 0;
  while (f.p.poll_event(e)) {
    switched += e.kind == SwitchEvent::switched;
    armed += e.kind == SwitchEvent::armed;
  }
  CHECK(switched == 3 && armed == 3);
  CHECK(f.p.dropped_events() == 0);
}
void rejection_keeps_old()
{
  Fixture f;
  f.initial();
  auto c = curve(2);
  CHECK(f.p.stage(c, {41, 2, 1, 50 * ms, UpdateKind::suffix}).code == StageCode::stale_session);
  CHECK(f.p.stage(c, {42, 2, 99, 50 * ms, UpdateKind::suffix}).code == StageCode::stale_base);
  CHECK(f.p.stage(c, {42, 2, 1, 50 * ms + 1, UpdateKind::suffix}).code == StageCode::off_grid);
  CHECK(f.p.stage(c, {42, 2, 1, 200 * ms, UpdateKind::suffix}).code == StageCode::outside_source);
  CHECK(f.p.stage(c, {42, 2, 1, 21 * ms, UpdateKind::suffix}).code == StageCode::late);
  CHECK(f.p.stage(c, {42, 2, 1, 50 * ms, UpdateKind::whole}).code == StageCode::busy);
  auto bad = curve(2, 100 * ms, true);
  CHECK(f.p.stage(bad, {42, 2, 1, 50 * ms, UpdateKind::suffix}));
  while (f.tick <= 70 * ms) {
    CHECK(f.cycle() == Playback::sample);
    CHECK(f.out.generation == 1 && f.out.q[0] == 1);
  }
  bool rejected = false;
  VersionEvent e;
  while (f.p.poll_event(e)) rejected |= e.kind == SwitchEvent::rejected_curve;
  CHECK(rejected);
  CHECK(f.p.active_version() == 1);
}
void prefill_deadline()
{
  Fixture f;
  f.initial();
  auto c = curve(2);
  CHECK(f.p.stage(c, {42, 2, 1, 26 * ms, UpdateKind::suffix}));
  while (f.tick <= 28 * ms) {
    CHECK(f.cycle(false) == Playback::sample);
    CHECK(f.out.generation == 1);
  }
  bool late = false;
  VersionEvent e;
  while (f.p.poll_event(e)) late |= e.kind == SwitchEvent::rejected_late;
  CHECK(late);
  f.p.step({8, 32});
  CHECK(f.p.reclaim() == 1);
}
void candidate_cannot_starve_active()
{
  Fixture f;
  f.initial();
  auto c = curve(2);
  CHECK(f.p.stage(c, {42, 2, 1, 60 * ms, UpdateKind::suffix}));
  auto extra = curve(3);
  CHECK(f.p.stage(extra, {42, 3, 1, 70 * ms, UpdateKind::suffix}).code == StageCode::busy && extra);
  while (f.tick <= 70 * ms) {
    const auto report = f.p.step({1, 8});
    CHECK(report.samples <= 1 && report.credits <= 8);
    CHECK(f.cycle(false) == Playback::sample);
    CHECK(f.out.generation == 1);
  }
  bool rejected = false;
  VersionEvent event;
  while (f.p.poll_event(event)) rejected |= event.kind == SwitchEvent::rejected_late;
  CHECK(rejected && f.p.active_version() == 1);
}
void shared_budget_reaches_both_versions()
{
  std::size_t active_calls = 0, candidate_calls = 0;
  VersionedPipeline<1> p(config());
  Sample<1> out;
  std::unique_ptr<PreparedTrajectory<1>> active = std::make_unique<CountedCurve>(1, active_calls);
  CHECK(p.stage(active, {42, 1, 0, 20 * ms, UpdateKind::whole}));
  for (std::uint64_t t = 0; t <= 20 * ms; t += ms) {
    p.step({8, 32});
    p.take(t, out);
  }
  CHECK(p.active_version() == 1);
  // Leave eight free slots in the active queue before adding a candidate.
  for (std::uint64_t t = 21 * ms; t <= 27 * ms; t += ms) {
    CHECK(p.take(t, out) == Playback::sample);
  }
  std::unique_ptr<PreparedTrajectory<1>> candidate =
    std::make_unique<CountedCurve>(2, candidate_calls);
  CHECK(p.stage(candidate, {42, 2, 1, 60 * ms, UpdateKind::suffix}));
  const auto before = active_calls;
  const auto shared = p.step({8, 32});
  CHECK(shared.samples == 8 && shared.credits <= 32);
  CHECK(active_calls - before == 4 && candidate_calls == 4);

  // Fill the active queue, then reuse its unused share for the candidate.
  p.step({8, 32});
  const auto candidate_before = candidate_calls;
  const auto reused = p.step({8, 32});
  CHECK(reused.samples == 8 && reused.credits <= 32);
  CHECK(candidate_calls - candidate_before == 8);
  p.cancel();
  CHECK(p.take(28 * ms, out) == Playback::cancelled);
  p.step({0, 4, 8});
  CHECK(p.reclaim() == 2);
}
void cancelled_and_clock()
{
  Fixture f;
  f.initial();
  auto c = curve(2);
  CHECK(f.p.stage(c, {42, 2, 1, 50 * ms, UpdateKind::suffix}));
  f.cycle();
  f.p.cancel();
  CHECK(f.cycle() == Playback::cancelled);
  CHECK(f.p.active_version() == 0);
  f.p.step({8, 32});
  CHECK(f.p.reclaim() == 2);
  CHECK(f.p.stage(c, {42, 3, 0, 100 * ms, UpdateKind::whole}).code == StageCode::stopped);
  Fixture g;
  g.initial();
  g.tick += ms;
  CHECK(g.cycle() == Playback::late);
  CHECK(g.p.active_version() == 0);
  auto d = curve();
  CHECK(g.p.stage(d, {42, 2, 0, 50 * ms, UpdateKind::whole}).code == StageCode::stopped);
  Fixture h;
  h.initial();
  h.tick -= 2 * ms;
  CHECK(h.cycle() == Playback::late);
}
void memory_final_and_budget()
{
  auto cfg = config();
  cfg.pipeline.max_retained_task_bytes = sizeof(Curve);
  VersionedPipeline<1> p(cfg);
  Sample<1> out;
  auto c = curve();
  CHECK(p.stage(c, {42, 1, 0, 20 * ms, UpdateKind::whole}));
  for (std::uint64_t t = 0; t <= 20 * ms; t += ms) {
    auto r = p.step({2, 3});
    CHECK(r.samples <= 2 && r.credits <= 3);
    p.take(t, out);
  }
  auto d = curve(2);
  CHECK(p.stage(d, {42, 2, 1, 50 * ms, UpdateKind::suffix}).code == StageCode::memory_budget);
  Fixture f;
  auto short_curve = curve(1, 2 * ms);
  CHECK(f.p.stage(short_curve, {42, 1, 0, 20 * ms, UpdateKind::whole}));
  while (f.tick <= 22 * ms) {
    f.cycle();
  }
  CHECK(f.out.final && f.p.view().complete);
  auto next = curve(2);
  CHECK(f.p.stage(next, {42, 2, 1, 40 * ms, UpdateKind::whole}));
  while (f.tick <= 40 * ms) {
    f.cycle();
  }
  CHECK(f.out.generation == 2);
  auto off = curve(3, ms + 1);
  CHECK(f.p.stage(off, {42, 3, 2, 60 * ms, UpdateKind::suffix}).code == StageCode::off_grid);
}
void concurrent_stress()
{
  auto cfg = config();
  cfg.pipeline.playback_capacity = 128;
  cfg.pipeline.playback_high_water = 96;
  VersionedPipeline<1> p(cfg);
  auto c = curve(1, 500 * ms);
  CHECK(p.stage(c, {42, 1, 0, 50 * ms, UpdateKind::whole}));
  AsyncWorker<1, VersionedPipeline<1>> worker(p, {8, 32}, std::chrono::microseconds(200));
  worker.start();
  std::atomic<bool> replace{false}, staged{false};
  std::thread ingress([&] {
    while (!replace.load()) std::this_thread::yield();
    auto next = curve(2, 300 * ms);
    CHECK(p.stage(next, {42, 2, 1, 150 * ms, UpdateKind::suffix}));
    staged = true;
  });
  Sample<1> out;
  for (std::uint64_t tick = 0; tick <= 300 * ms; tick += ms) {
    const auto r = p.take(tick, out);
    if (tick == 60 * ms) {
      replace = true;
      while (!staged.load()) std::this_thread::yield();
    }
    if (tick >= 50 * ms) {
      CHECK(r == Playback::sample);
      CHECK(out.generation == (tick < 150 * ms ? 1U : 2U));
    }
    std::this_thread::sleep_for(std::chrono::microseconds(300));
  }
  ingress.join();
  worker.stop();
  CHECK(p.reclaim() == 1);
  CHECK(p.active_version() == 2);
}
int main()
{
  successful_switch();
  rejection_keeps_old();
  prefill_deadline();
  candidate_cannot_starve_active();
  shared_budget_reaches_both_versions();
  cancelled_and_clock();
  memory_final_and_budget();
  concurrent_stress();
  std::cout << "PASS " << checks << " versioned playback checks\n";
}
