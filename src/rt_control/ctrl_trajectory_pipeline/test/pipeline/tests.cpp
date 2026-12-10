#include "ctrl_trajectory_pipeline/pipeline/async_worker.hpp"
#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>

using namespace trajectory_pipeline;
#define CHECK(x)                                                                      \
  do {                                                                                \
    if (!(x)) throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #x); \
  } while (false)
constexpr std::uint64_t tick = 1000000;
using Core = Pipeline<2>;
PipelineConfiguration config(std::size_t ready = 32, std::size_t high = 0)
{
  return {tick, 4, ready, high ? high : ready, 16 * 1024 * 1024};
}
std::unique_ptr<Waypoints<2>> points(std::size_t count = 11, std::uint64_t spacing = 10 * tick)
{
  auto value = std::make_unique<Waypoints<2>>(count);
  for (std::size_t k = 0; k < count; ++k) {
    Knot<2> p;
    p.offset_ns = k * spacing;
    const double t = static_cast<double>(p.offset_ns) * 1e-9;
    for (std::size_t j = 0; j < 2; ++j) {
      const double scale = static_cast<double>(j + 1);
      p.q[j] = scale * t * t * t;
      p.v[j] = scale * 3 * t * t;
      p.a[j] = scale * 6 * t;
    }
    value->append(p);
  }
  return value;
}
template <unsigned Degree = 5>
std::unique_ptr<PreparedTrajectory<2>> task(
  std::size_t count = 11, std::uint64_t spacing = 10 * tick)
{
  return HermiteFactory<2, Degree>().prepare(points(count, spacing));
}
template <class F>
void rejects(F f)
{
  bool failed = false;
  try {
    f();
  } catch (const std::exception &) {
    failed = true;
  }
  CHECK(failed);
}

// A real, small function-format adapter proves that the core is independent of
// waypoints. This is a test sine function, not a TimeOpt implementation.
struct FunctionInput final : InputPayload
{
  std::uint64_t duration{10 * tick};
  std::string_view format() const noexcept override { return "test/sine"; }
};
class SineTrajectory final : public PreparedTrajectory<2>
{
public:
  explicit SineTrajectory(std::uint64_t duration) : duration_(duration) {}
  std::uint64_t duration_ns() const noexcept override { return duration_; }
  std::size_t retained_bytes() const noexcept override { return sizeof(*this); }
  AlgorithmStep advance(std::uint64_t offset, Sample<2> & out) noexcept override
  {
    const double t = static_cast<double>(offset) * 1e-9;
    out.q.fill(std::sin(t));
    out.v.fill(std::cos(t));
    out.a.fill(-std::sin(t));
    return AlgorithmStep::sample;
  }

private:
  std::uint64_t duration_;
};
class SineFactory final : public AlgorithmFactory<2>
{
public:
  std::string_view input_format() const noexcept override { return "test/sine"; }
  std::unique_ptr<PreparedTrajectory<2>> prepare(std::unique_ptr<InputPayload> input) const override
  {
    const auto * value = dynamic_cast<const FunctionInput *>(input.get());
    if (!value || !value->duration) throw std::invalid_argument("invalid test function");
    return std::make_unique<SineTrajectory>(value->duration);
  }
};
InputRouter<2> router()
{
  InputRouter<2> result;
  result.add_algorithm("cubic", std::make_unique<HermiteFactory<2, 3>>());
  result.add_algorithm("quintic", std::make_unique<HermiteFactory<2, 5>>());
  result.add_algorithm("sine", std::make_unique<SineFactory>());
  result.add_route("point_a", "cubic");
  result.add_route("point_b", "quintic");
  result.add_route("function", "sine");
  result.freeze();
  return result;
}

void ring_wrap_and_backpressure()
{
  SpscRing<std::uint64_t> ring(3);
  CHECK(!ring.front());
  for (std::uint64_t base = 0; base < 30000; base += 3) {
    for (std::uint64_t i = 0; i < 3; ++i) CHECK(ring.push(base + i));
    CHECK(!ring.push(999));
    for (std::uint64_t i = 0; i < 3; ++i) {
      CHECK(ring.front() && *ring.front() == base + i);
      ring.pop();
    }
  }
}

void production_budget_boundaries()
{
  const WorkBudget budget{8, 32};
  CHECK(budget.sample_limit(0) == 8);
  CHECK(budget.sample_limit(16) == 8);
  for (std::size_t band = 1; band <= 8; ++band) {
    const auto boundary = band * 1024;
    CHECK(budget.sample_limit(boundary - 1) == 9 - band);
    CHECK(budget.sample_limit(boundary) == 8 - band);
    CHECK(budget.sample_limit(boundary + 1) == 8 - band);
  }
  CHECK(budget.sample_limit(9 * 1024) == 0);
  CHECK(budget.sample_limit(std::numeric_limits<std::size_t>::max()) == 0);
  const WorkBudget zero{};
  CHECK(zero.sample_limit(0) == 0);
  CHECK(zero.sample_limit(std::numeric_limits<std::size_t>::max()) == 0);
}

void production_budget_shares_preserve_nominal()
{
  const WorkBudget budget{8, 32};
  const auto first = budget.share(3);
  CHECK(first.samples == 3 && first.work_units == 11 && first.nominal_samples == 8);
  CHECK(first.sample_limit(2048) == 3);
  const auto second = budget.remaining(3, 11).share(2);
  CHECK(second.samples == 3 && second.work_units == 11 && second.nominal_samples == 8);
  CHECK(second.sample_limit(2048) == 3);
  const auto last = budget.remaining(6, 22).share(1);
  CHECK(last.samples == 2 && last.work_units == 10 && last.nominal_samples == 8);
  CHECK(last.sample_limit(2048) == 2);
  CHECK(first.samples + second.samples + last.samples == budget.samples);
  CHECK(first.work_units + second.work_units + last.work_units == budget.work_units);

  // An earlier producer uses less than its share: the next one can use the rest.
  const auto reused = budget.remaining(1, 2).share(1);
  CHECK(reused.samples == 7 && reused.work_units == 30 && reused.nominal_samples == 8);
  CHECK(reused.sample_limit(2048) == 6);
  const auto nested = reused.remaining(2, 3).share(1);
  CHECK(nested.nominal_samples == 8 && nested.sample_limit(6144) == 2);
  const auto exhausted = budget.remaining(9, 33);
  CHECK(exhausted.samples == 0 && exhausted.work_units == 0 && exhausted.nominal_samples == 8);
  CHECK(exhausted.sample_limit(0) == 0);
  const auto none = budget.share(0);
  CHECK(none.samples == 0 && none.work_units == 0 && none.nominal_samples == 8);
  const auto maximum = std::numeric_limits<std::size_t>::max();
  const WorkBudget huge{maximum, maximum};
  const auto half = huge.share(2);
  CHECK(half.samples == maximum / 2 + 1 && half.work_units == maximum / 2 + 1);
  CHECK(half.nominal_samples == maximum);
  CHECK(huge.sample_limit(maximum) == maximum - maximum / 1024);
  CHECK(half.sample_limit(maximum) == half.samples);
}

void queued_occupancy_controls_production()
{
  Core pipeline(config(8192));
  auto prepared = task(2, 20000 * tick);
  CHECK(pipeline.submit(prepared, 0));
  CHECK(pipeline.step({1024, 2048}).samples == 1024);
  CHECK(pipeline.ready_count() == 1024);
  const auto reduced = pipeline.step({8, 32});
  CHECK(reduced.samples == 7 && reduced.credits <= 32);
  CHECK(pipeline.ready_count() == 1031);

  Core::Output output;
  for (std::uint64_t i = 0; i < 8; ++i) {
    CHECK(pipeline.take(i * tick, 0, 0, output) == Playback::sample);
    CHECK(output.due_ns == i * tick);
  }
  CHECK(pipeline.ready_count() == 1023);
  const auto restored = pipeline.step({8, 32});
  CHECK(restored.samples == 8 && restored.credits <= 32);
  CHECK(pipeline.ready_count() == 1031);

  for (const bool cancel : {false, true}) {
    Core full(config(8192));
    auto source = task(2, (cancel ? 20000 : 8191) * tick);
    const auto receipt = full.submit(source, 0);
    CHECK(receipt);
    CHECK(full.step({8192, 9000}).samples == 8192);
    CHECK(full.ready_count() == 8192);
    if (cancel) full.cancel_through(receipt.generation);
    const auto retired = full.step({8, 32});
    CHECK(retired.samples == 0 && retired.retired == 1 && retired.credits <= 32);
    CHECK(full.ready_count() == 8192 && full.reclaim() == 1);
  }
}

template <unsigned Degree>
void bounded_equivalence()
{
  Core pipeline(config(7));
  auto prepared = task<Degree>();
  CHECK(pipeline.submit(prepared, 50 * tick) && !prepared);
  Core::Output output;
  for (std::uint64_t n = 0; n <= 100; ++n) {
    for (int k = 0; k < 2; ++k) {
      const auto r = pipeline.step({3, 3});
      CHECK(r.credits <= 3 && r.samples <= 3);
    }
    CHECK(pipeline.take(50 * tick + n * tick, 0, 4, output) == Playback::sample);
    CHECK(output.due_ns == 50 * tick + n * tick);
    const double t = static_cast<double>(n) * 0.001;
    for (std::size_t j = 0; j < 2; ++j) {
      const double scale = static_cast<double>(j + 1);
      CHECK(std::abs(output.q[j] - scale * t * t * t) < 1e-14);
      CHECK(std::abs(output.v[j] - scale * 3 * t * t) < 1e-12);
      CHECK(std::abs(output.a[j] - scale * 6 * t) < 1e-9);
    }
    CHECK(output.final == (n == 100));
  }
  pipeline.step({1, 1});
  CHECK(pipeline.reclaim() == 1);
  CHECK(pipeline.retained_bytes() == 0);
}

void dense_knots_have_bounded_work()
{
  Core pipeline(config());
  auto prepared = task(101, 10000);
  CHECK(pipeline.submit(prepared, 50 * tick));
  Core::Output out;
  pipeline.step({1, 3});
  CHECK(pipeline.take(50 * tick, 0, 2, out) == Playback::sample);
  const auto r = pipeline.step({4, 4});
  CHECK(r.credits == 4 && r.samples == 0);
  for (int k = 0; k < 30; ++k) CHECK(pipeline.step({4, 4}).credits <= 4);
  CHECK(pipeline.take(51 * tick, 0, 2, out) == Playback::sample && out.final);
}
void separate_point_and_work_budget()
{
  Core pipeline(config(16));
  auto prepared = task();
  CHECK(pipeline.submit(prepared, 0));
  auto r = pipeline.step({4, 100});
  CHECK(r.samples == 4 && r.credits == 6);
  r = pipeline.step({10, 2});
  CHECK(r.samples == 2 && r.credits == 2);
  CHECK(pipeline.step({0, 20}).credits == 0);
  CHECK(pipeline.step({20, 0}).credits == 0);
}
void high_water_preserves_cursor()
{
  Core pipeline(config(8192, 3));
  auto prepared = task();
  CHECK(pipeline.submit(prepared, 0));
  CHECK(pipeline.step({100, 100}).samples == 3);
  CHECK(pipeline.ready_count() == 3);
  CHECK(pipeline.step({100, 100}).credits == 0);
  Core::Output out;
  for (std::uint64_t i = 0; i < 101; ++i) {
    CHECK(pipeline.take(i * tick, 0, 1, out) == Playback::sample);
    CHECK(out.due_ns == i * tick);
    pipeline.step({8, 8});
  }
}
void cancellation_fences_stale_points()
{
  Core pipeline(config(7));
  auto first = task();
  auto r = pipeline.submit(first, 50 * tick);
  CHECK(r);
  pipeline.step({100, 100});
  pipeline.cancel_through(r.generation);
  auto second = task();
  CHECK(pipeline.submit(second, 100 * tick));
  Core::Output out;
  for (int k = 0; k < 3; ++k)
    CHECK(pipeline.take(50 * tick, 0, 2, out) == Playback::discard_budget_exhausted);
  CHECK(pipeline.take(50 * tick, 0, 2, out) == Playback::cancelled);
  pipeline.step({16, 16});
  CHECK(pipeline.take(99 * tick, 0, 2, out) == Playback::waiting);
  CHECK(pipeline.take(100 * tick, 0, 2, out) == Playback::sample && out.generation == 2);
}
void time_axis_is_not_stretched()
{
  Core pipeline(config());
  auto prepared = task();
  CHECK(pipeline.submit(prepared, 50 * tick));
  pipeline.step({16, 16});
  Core::Output out;
  CHECK(pipeline.take(49 * tick, 0, 2, out) == Playback::waiting);
  CHECK(pipeline.take(50 * tick + 1000, 0, 2, out) == Playback::late);
  CHECK(pipeline.take(50 * tick + 1000, 1000, 2, out) == Playback::sample);
  CHECK(out.due_ns == 50 * tick);
}
void partial_final_tick()
{
  Core pipeline(config());
  auto prepared = task(2, 1500000);
  CHECK(pipeline.submit(prepared, 0));
  CHECK(pipeline.step({16, 16}).samples == 3);
  Core::Output out;
  for (std::uint64_t i = 0; i < 3; ++i)
    CHECK(pipeline.take(i * tick, 0, 2, out) == Playback::sample);
  CHECK(out.final && out.due_ns == 2 * tick);
  CHECK(std::abs(out.q[0] - std::pow(.0015, 3)) < 1e-14);
}
void dynamic_storage_and_long_trajectory()
{
  auto input = std::make_unique<Waypoints<2>>();
  CHECK(input->capacity() == 8192);
  for (std::uint64_t i = 0; i < 20000; ++i) {
    Knot<2> p;
    p.offset_ns = i * tick;
    input->append(p);
  }
  CHECK(input->capacity() == 24576);
  auto prepared = HermiteFactory<2, 5>().prepare(std::move(input));
  Core pipeline(config(8192, 64));
  CHECK(pipeline.submit(prepared, 0));
  Core::Output out;
  for (std::uint64_t i = 0; i < 20000; ++i) {
    const auto r = pipeline.step({8, 32});
    CHECK(r.samples <= 8 && r.credits <= 32);
    CHECK(pipeline.take(i * tick, 0, 2, out) == Playback::sample);
    CHECK(out.due_ns == i * tick && out.q[0] == 0);
  }
  CHECK(out.final);
}
void memory_budget_keeps_ownership()
{
  auto prepared = task();
  auto c = config();
  c.max_retained_task_bytes = prepared->retained_bytes() - 1;
  Core pipeline(c);
  CHECK(pipeline.submit(prepared, 0).status == Admission::memory_budget);
  CHECK(prepared && pipeline.retained_bytes() == 0);
}
void full_queue_and_overlap()
{
  Core pipeline(config());
  for (std::uint64_t i = 0; i < 4; ++i) {
    auto p = task();
    CHECK(pipeline.submit(p, i * 101 * tick));
  }
  auto p = task();
  CHECK(pipeline.submit(p, 404 * tick).status == Admission::full && p);
  CHECK(pipeline.submit(p, 0).status == Admission::time_overlap && p);
}
void reject_bad_input_and_configuration()
{
  rejects([] { Core p(PipelineConfiguration{}); });
  rejects([] { HermiteFactory<2, 3>().prepare(points(1)); });
  rejects([] { HermiteFactory<2, 3>().prepare(points(2, 0)); });
  rejects([] {
    auto p = points(2);
    Knot<2> bad;
    bad.offset_ns = 30 * tick;
    bad.q[0] = NAN;
    p->append(bad);
    HermiteFactory<2, 3>().prepare(std::move(p));
  });
  Core pipeline(config());
  auto p = task();
  CHECK(pipeline.submit(p, UINT64_MAX).status == Admission::invalid_task && p);
}
void routes_select_algorithm_and_format()
{
  auto routes = router();
  rejects([&] { routes.add_route("late", "cubic"); });
  rejects([&] { routes.prepare("missing", points()); });
  rejects([&] { routes.prepare("function", points()); });
  rejects([&] { routes.prepare("point_a", std::make_unique<FunctionInput>()); });
  // Endpoints from q=t^5: quintic reconstructs it, cubic does not.
  for (const std::string route : {"point_a", "point_b"}) {
    auto input = std::make_unique<Waypoints<2>>();
    Knot<2> l, r;
    r.offset_ns = 1000 * tick;
    r.q.fill(1);
    r.v.fill(5);
    r.a.fill(20);
    input->append(l);
    input->append(r);
    auto prepared = routes.prepare(route, std::move(input));
    Core pipeline(config(64));
    CHECK(pipeline.submit(prepared, 0));
    Core::Output out;
    for (std::uint64_t i = 0; i <= 500; ++i) {
      pipeline.step({4, 16});
      CHECK(pipeline.take(i * tick, 0, 4, out) == Playback::sample);
    }
    if (route == "point_b")
      CHECK(std::abs(out.q[0] - .03125) < 1e-14);
    else
      CHECK(std::abs(out.q[0] - .03125) > .1);
  }
}
void distinct_function_input_uses_same_pipeline()
{
  auto routes = router();
  auto prepared = routes.prepare("function", std::make_unique<FunctionInput>());
  Core pipeline(config());
  CHECK(pipeline.submit(prepared, 0));
  Core::Output out;
  pipeline.step({16, 32});
  for (std::uint64_t i = 0; i <= 10; ++i) {
    CHECK(pipeline.take(i * tick, 0, 4, out) == Playback::sample);
    CHECK(std::abs(out.q[0] - std::sin(static_cast<double>(i) * .001)) < 1e-14);
  }
}
void output_overflow_is_not_played()
{
  auto input = std::make_unique<Waypoints<2>>();
  Knot<2> a, b;
  a.q.fill(-1e308);
  b.q.fill(1e308);
  b.offset_ns = tick;
  input->append(a);
  input->append(b);
  auto p = HermiteFactory<2, 5>().prepare(std::move(input));
  Core pipeline(config());
  CHECK(pipeline.submit(p, 0));
  const auto r = pipeline.step({4, 16});
  CHECK(r.errors == 1 && r.samples == 0);
  Core::Output out;
  out.q.fill(42);
  CHECK(pipeline.take(0, 0, 4, out) == Playback::algorithm_error && out.q[0] == 42);
}
void close_blocks_ingress_and_playback()
{
  Core pipeline(config());
  auto p = task();
  CHECK(pipeline.submit(p, 0));
  pipeline.step({8, 16});
  pipeline.close();
  p = task();
  CHECK(pipeline.submit(p, 0).status == Admission::closed && p);
  Core::Output out;
  CHECK(pipeline.take(0, 0, 32, out) == Playback::cancelled);
  pipeline.step({8, 16});
  CHECK(pipeline.reclaim() == 1);
}
void actual_three_thread_handoff()
{
  Core pipeline(config(11));
  constexpr std::uint64_t jobs = 2000, count = 11;
  std::atomic_bool stop{false}, failed{false};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
  std::thread producer([&] {
    for (std::uint64_t g = 1; g <= jobs && !stop.load(); ++g) {
      auto p = task(2, (count - 1) * tick);
      while (!stop.load()) {
        auto r = pipeline.submit(p, (g - 1) * count * tick);
        if (r) {
          if (r.generation != g) failed.store(true);
          break;
        }
        if (r.status != Admission::full) failed.store(true);
        std::this_thread::yield();
      }
    }
  });
  std::thread worker([&] {
    while (!stop.load()) {
      const auto r = pipeline.step({4, 8});
      if (r.samples > 4 || r.credits > 8) failed.store(true);
      if (!r.samples) std::this_thread::yield();
    }
  });
  Core::Output out;
  std::uint64_t delivered = 0;
  while (delivered < jobs * count && std::chrono::steady_clock::now() < deadline) {
    auto r = pipeline.take(delivered * tick, 0, 3, out);
    if (r == Playback::sample) {
      if (out.generation != delivered / count + 1 || out.due_ns != delivered * tick)
        failed.store(true);
      ++delivered;
    } else if (r != Playback::empty)
      failed.store(true);
    else
      std::this_thread::yield();
  }
  stop.store(true);
  producer.join();
  worker.join();
  CHECK(!failed.load() && delivered == jobs * count);
  // The worker may be waiting for space in the retirement ring when stopped.
  // Free that space first, then retire the final completed task and reclaim it.
  pipeline.reclaim();
  pipeline.step({8, 16});
  pipeline.reclaim();
  CHECK(pipeline.retained_bytes() == 0);
}
void parallel_input_routes_serialize_admission()
{
  auto routes = router();
  Core pipeline(config(32));
  std::array<Receipt, 2> receipts;
  std::thread first([&] {
    auto p = routes.prepare("point_a", points());
    receipts[0] = pipeline.submit(p, 0);
  });
  std::thread second([&] {
    auto p = routes.prepare("point_b", points());
    receipts[1] = pipeline.submit(p, 0);
  });
  first.join();
  second.join();
  CHECK(
    static_cast<int>(static_cast<bool>(receipts[0])) +
      static_cast<int>(static_cast<bool>(receipts[1])) ==
    1);
  CHECK(
    receipts[0].status == Admission::time_overlap || receipts[1].status == Admission::time_overlap);
}
void actual_worker_start_stop()
{
  Core pipeline(config(32));
  auto p = task(2, 10 * tick);
  CHECK(pipeline.submit(p, 0));
  AsyncWorker<2> worker(pipeline, {4, 8}, std::chrono::microseconds(100));
  worker.start();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (pipeline.ready_count() < 11 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::yield();
  const bool ready = pipeline.ready_count() == 11;
  worker.stop();
  worker.stop();
  CHECK(ready);
  rejects([&] { worker.start(); });
  Core::Output out;
  for (std::uint64_t i = 0; i <= 10; ++i)
    CHECK(pipeline.take(i * tick, 0, 2, out) == Playback::sample);
  pipeline.close();
  pipeline.step({4, 8});
  pipeline.reclaim();
}

int main()
{
  try {
    ring_wrap_and_backpressure();
    production_budget_boundaries();
    production_budget_shares_preserve_nominal();
    queued_occupancy_controls_production();
    bounded_equivalence<3>();
    bounded_equivalence<5>();
    dense_knots_have_bounded_work();
    separate_point_and_work_budget();
    high_water_preserves_cursor();
    cancellation_fences_stale_points();
    time_axis_is_not_stretched();
    partial_final_tick();
    dynamic_storage_and_long_trajectory();
    memory_budget_keeps_ownership();
    full_queue_and_overlap();
    reject_bad_input_and_configuration();
    routes_select_algorithm_and_format();
    distinct_function_input_uses_same_pipeline();
    output_overflow_is_not_played();
    close_blocks_ingress_and_playback();
    actual_three_thread_handoff();
    parallel_input_routes_serialize_admission();
    actual_worker_start_stop();
    std::cout << "PASS: 23 cases; 20000-point dynamic input; 22000 concurrent samples\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
