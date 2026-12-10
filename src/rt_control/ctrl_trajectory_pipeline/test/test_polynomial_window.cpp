#include "ctrl_trajectory_pipeline/polynomial_window.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <thread>
#include <vector>

namespace cp = ctrl_trajectory_pipeline;
namespace ci = ctrl_trajectory_interpolation;
thread_local bool track_allocations = false;
thread_local std::size_t allocations = 0;
void * operator new(std::size_t bytes)
{
  if (track_allocations) {
    ++allocations;
  }
  if (void * memory = std::malloc(bytes == 0 ? 1 : bytes)) {
    return memory;
  }
  throw std::bad_alloc();
}
void * operator new[](std::size_t bytes)
{
  return ::operator new(bytes);
}
void operator delete(void * memory) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory) noexcept
{
  std::free(memory);
}
void operator delete(void * memory, std::size_t) noexcept
{
  std::free(memory);
}
void operator delete[](void * memory, std::size_t) noexcept
{
  std::free(memory);
}

void check(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}
template <class F>
void rejects(F && operation)
{
  try {
    operation();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Invalid window configuration accepted");
}
const ci::ResourceLimits limits{8, 100, 100, 100};
cp::PolynomialWindowConfiguration configuration()
{
  return {3, 8192, 64, 16, .001, 0, 1'800'000'000'000'012'345};
}
ci::PointTrajectory points()
{
  ci::PointTrajectory result{
    3, {0, .001333333333, .002777777777, .004250333333, .0081371234567}, {}, {}, {}};
  const double positions[]{0, .000001, .0000015, .000003, .000004};
  const double velocities[]{.001, .0002, -.0005, .0001, 0};
  const double accelerations[]{0, 1, -.5, .2, 0};
  for (std::size_t p = 0; p < result.times.size(); ++p) {
    for (unsigned j = 1; j <= 3; ++j) {
      result.positions.push_back(positions[p] * j);
      result.velocities.push_back(velocities[p] * j);
      result.accelerations.push_back(accelerations[p] * j);
    }
  }
  return result;
}
ci::PreparedTrajectory curve(bool quintic)
{
  auto input = points();
  if (quintic) {
    return ci::PreparedTrajectory::quintic(input, .01, limits);
  }
  input.accelerations.clear();
  return ci::PreparedTrajectory::cubic(input, .01, limits);
}
void prefill(cp::PolynomialWindow & window)
{
  for (unsigned i = 0; i < 10000 && !window.worker_done(); ++i) {
    const auto report = window.step({3, 4});
    check(report.samples <= 3 && report.credits <= 4 && report.errors == 0, "Worker exceeded N/B");
  }
  check(window.worker_done(), "Prefill did not finish");
}
bool same(const double * a, const double * b, std::size_t n)
{
  return std::memcmp(a, b, n * sizeof(double)) == 0;
}
void compare(cp::PolynomialWindow & window, const ci::PreparedTrajectory & original, double time)
{
  double q[3], v[3], a[3], expected_q[3], expected_v[3], expected_a[3];
  check(
    window.take_seconds(time, {q, v, a, 3}) == cp::WindowPlayback::Sample,
    "Window did not cover requested time");
  check(
    original.sample(time, {expected_q, expected_v, expected_a, 3}) == ci::SampleStatus::Ok,
    "Original cannot evaluate test time");
  check(
    same(q, expected_q, 3) && same(v, expected_v, 3) && same(a, expected_a, 3),
    "Window changed original q/v/a");
  cp::WindowInfo info{};
  check(
    window.front_window(info) && info.begin_seconds <= time && info.end_seconds >= time &&
      info.end_seconds - info.begin_seconds <= .001 &&
      info.begin_seconds >= info.source_begin_seconds &&
      info.end_seconds <= info.source_end_seconds,
    "Window crossed an original knot or exceeded one millisecond");
}
void boundaries_and_clocks()
{
  for (bool quintic : {false, true}) {
    const auto original = curve(quintic);
    auto config = configuration();
    cp::PolynomialWindow window(config, original);
    check(
      window.capacity() == 8192 &&
        window.storage_bytes() == cp::PolynomialWindow::estimated_storage_bytes(config),
      "Preallocation estimate differs from retained storage");
    prefill(window);
    check(
      window.ready_until_seconds() == original.duration(), "Ready horizon lost final precision");
    auto times = points().times;
    for (const double knot : points().times) {
      if (knot > 0) {
        times.push_back(std::nextafter(knot, 0.));
      }
      if (knot < original.duration()) {
        times.push_back(std::nextafter(knot, original.duration()));
      }
    }
    for (double t = 0; t < original.duration(); t += .000317) {
      times.push_back(t);
    }
    std::sort(times.begin(), times.end());
    for (const auto t : times) {
      compare(window, original, t);
    }
    double q[3], v[3], a[3], last_q[3], last_v[3], last_a[3];
    check(
      window.take_seconds(original.duration() + .0001, {q, v, a, 3}) ==
        cp::WindowPlayback::AfterEnd,
      "Window extrapolated beyond the non-grid endpoint");
    original.sample(original.duration(), {last_q, last_v, last_a, 3});
    check(
      window.copy_final({q, v, a, 3}) && same(q, last_q, 3) && same(v, last_v, 3) &&
        same(a, last_a, 3),
      "AfterEnd lost the exact final command");

    cp::PolynomialWindow clocked(config, original);
    prefill(clocked);
    std::int64_t elapsed = 0;
    for (unsigned tick = 0; static_cast<double>(elapsed) * 1e-9 < original.duration(); ++tick) {
      check(
        clocked.take_at_ns(config.origin_ns + elapsed, {q, v, a, 3}) == cp::WindowPlayback::Sample,
        "999/1001 us clock jitter was treated as a grid error");
      original.sample(static_cast<double>(elapsed) * 1e-9, {last_q, last_v, last_a, 3});
      check(
        same(q, last_q, 3) && same(v, last_v, 3) && same(a, last_a, 3),
        "Absolute origin lost nanosecond precision");
      elapsed += tick % 2 == 0 ? 999'000 : 1'001'000;
    }
    check(
      clocked.take_at_ns(config.origin_ns + elapsed, {q, v, a, 3}) == cp::WindowPlayback::AfterEnd,
      "Non-grid finish was not detected");
    config.first_time_seconds = .00187654321;
    cp::PolynomialWindow suffix(config, original);
    prefill(suffix);
    cp::WindowInfo first{};
    check(
      suffix.front_window(first) && first.begin_seconds == config.first_time_seconds &&
        first.source_begin_seconds == points().times[1],
      "Elapsed prefix was regenerated or rounded");
    compare(suffix, original, config.first_time_seconds);
    compare(suffix, original, .002001);
  }
  const auto original = curve(false);
  auto config = configuration();
  config.first_time_seconds = points().times[1];
  cp::PolynomialWindow right(config, original);
  prefill(right);
  cp::WindowInfo info{};
  check(
    right.front_window(info) && info.source_begin_seconds == config.first_time_seconds,
    "A knot start selected the left segment");
  compare(right, original, config.first_time_seconds);
}
void budgets_and_failures()
{
  ci::PointTrajectory tiny{
    3, {0, .0002, .0004, .002}, std::vector<double>(12), std::vector<double>(12), {}};
  const auto original = ci::PreparedTrajectory::cubic(tiny, .01, limits);
  auto config = configuration();
  config.high_water = 2;
  cp::PolynomialWindow window(config, original);
  check(
    window.step({0, 100}).credits == 0 && window.step({100, 0}).credits == 0,
    "Zero budget performed work");
  auto report = window.step({1, 1});
  check(report.credits == 1 && report.samples == 0, "Original segment lookup was not budgeted");
  report = window.step({1, 1});
  check(report.credits == 1 && report.samples == 1, "Window generation ignored N/B");
  report = window.step({100, 1});
  check(report.credits == 1 && report.samples == 0, "Knot traversal was not budgeted");
  report = window.step({100, 100});
  check(
    report.samples == 1 && window.ready_count() == 2 && window.step({100, 100}).credits == 0,
    "High-water backpressure failed");
  double q[3], v[3], a[3];
  check(
    window.take_seconds(.0002, {q, v, a, 3}) == cp::WindowPlayback::Sample,
    "Cannot consume high-water queue");
  check(
    window.step({1, 3}).samples == 1 && window.ready_count() == 2,
    "Producer did not resume after consumption");

  auto sparse = points();
  sparse.times = {0, .03};
  sparse.positions.resize(6);
  sparse.velocities.resize(6);
  sparse.accelerations.clear();
  const auto longer = ci::PreparedTrajectory::cubic(sparse, .1, limits);
  config = configuration();
  config.discard_budget = 2;
  cp::PolynomialWindow limited(config, longer);
  check(
    limited.take_seconds(0, {q, v, a, 3}) == cp::WindowPlayback::Starved,
    "Missing prefill was hidden");
  prefill(limited);
  const auto before = limited.ready_count();
  q[0] = 42;
  check(
    limited.take_seconds(.02, {q, v, a, 3}) == cp::WindowPlayback::DiscardBudgetExceeded &&
      before - limited.ready_count() == 2 && q[0] == 42,
    "Missed periods performed unbounded catch-up");
  check(
    limited.take_seconds(.019, {q, v, a, 3}) == cp::WindowPlayback::ClockBackward,
    "Backward clock accepted");
  check(
    limited.take_seconds(NAN, {q, v, a, 3}) == cp::WindowPlayback::InvalidTime,
    "Nonfinite time accepted");
  check(
    limited.take_at_ns(-1, {q, v, a, 3}) == cp::WindowPlayback::InvalidTime,
    "Negative clock accepted");
  check(
    limited.take_seconds(.02, {nullptr, v, a, 3}) == cp::WindowPlayback::InvalidOutput,
    "Invalid output accepted");
  config = configuration();
  config.first_time_seconds = .001;
  cp::PolynomialWindow waiting(config, longer);
  check(
    waiting.take_seconds(.0009, {q, v, a, 3}) == cp::WindowPlayback::Waiting,
    "Pre-start time was extrapolated");
  config = configuration();
  config.capacity = 8193;
  cp::PolynomialWindow expanded(config, original);
  check(expanded.capacity() == 16384, "Non-RT capacity did not expand in 8192 blocks");
  config.capacity = std::numeric_limits<std::size_t>::max();
  rejects([&] { cp::PolynomialWindow::estimated_storage_bytes(config); });
  config = configuration();
  config.max_window_seconds = .0011;
  rejects([&] { cp::PolynomialWindow invalid(config, original); });
  config = configuration();
  config.high_water = 0;
  rejects([&] { cp::PolynomialWindow invalid(config, original); });
  config = configuration();
  config.first_time_seconds = original.duration();
  rejects([&] { cp::PolynomialWindow invalid(config, original); });
  config = configuration();
  ci::PreparedTrajectory empty;
  rejects([&] { cp::PolynomialWindow invalid(config, empty); });
}
void allocation_and_reuse()
{
  ci::PointTrajectory input{3, {0, .0033333, .1, 1, 3, 6, 9.0015}, {}, {}, {}};
  for (std::size_t k = 0; k < input.times.size(); ++k) {
    for (unsigned j = 1; j <= 3; ++j) {
      input.positions.push_back(static_cast<double>(k) * j * .01);
      input.velocities.push_back(0);
    }
  }
  const auto original = ci::PreparedTrajectory::cubic(input, 4, limits);
  const auto config = configuration();
  cp::PolynomialWindow window(config, original);
  double q[3], v[3], a[3], eq[3], ev[3], ea[3];
  std::size_t generated = 0;
  bool okay = true;
  allocations = 0;
  track_allocations = true;
  for (std::int64_t tick = 0; tick <= 9001; ++tick) {
    const auto report = window.step({8, 10});
    generated += report.samples;
    const auto time = static_cast<double>(tick) * .001;
    const auto actual = window.take_seconds(time, {q, v, a, 3});
    original.sample(time, {eq, ev, ea, 3});
    okay = okay && report.errors == 0 && actual == cp::WindowPlayback::Sample && same(q, eq, 3) &&
           same(v, ev, 3) && same(a, ea, 3);
  }
  window.step({8, 10});
  okay =
    okay && window.take_seconds(original.duration(), {q, v, a, 3}) == cp::WindowPlayback::Sample;
  okay = okay && window.copy_final({q, v, a, 3});
  track_allocations = false;
  check(
    okay && allocations == 0 && generated > 8192, "Live ring wrap changed the curve or allocated");

  // The non-RT owner keeps the source until both window owners have stopped.
  // Borrowing descriptors must not add shared ownership on either live path.
  auto owner = std::make_shared<const ci::PreparedTrajectory>(curve(false));
  const std::weak_ptr<const ci::PreparedTrajectory> lifetime = owner;
  {
    cp::PolynomialWindow retained(configuration(), *owner);
    prefill(retained);
    owner->sample(.002, {eq, ev, ea, 3});
    check(
      retained.take_seconds(.002, {q, v, a, 3}) == cp::WindowPlayback::Sample && same(q, eq, 3) &&
        same(v, ev, 3) && same(a, ea, 3) && owner.use_count() == 1,
      "Borrowed source changed state or acquired shared ownership");
  }
  owner.reset();
  check(lifetime.expired(), "Window retained source ownership after both owners stopped");
}

void compact_storage_and_progressive_source()
{
  ci::PointTrajectory input{
    14, {0, 1}, std::vector<double>(28), std::vector<double>(28), std::vector<double>(28)};
  const auto wide_source = ci::PreparedTrajectory::quintic(input, 1, {14, 2, 0, 0});
  auto config = configuration();
  config.joints = 14;
  cp::PolynomialWindow wide(config, wide_source);
  check(
    wide.storage_bytes() == cp::PolynomialWindow::estimated_storage_bytes(config) &&
      wide.storage_bytes() < 512 * 1024,
    "Fourteen-axis windows retained per-window joint coefficients");
  config.capacity = 16384;
  cp::PolynomialWindow expanded(config, wide_source);
  check(
    expanded.storage_bytes() == cp::PolynomialWindow::estimated_storage_bytes(config) &&
      expanded.storage_bytes() - wide.storage_bytes() <= 512 * 1024,
    "Another window block allocated another all-joint coefficient matrix");
  config.capacity = 8192;
  config.joints = 3;
  const auto narrow_source = curve(true);
  cp::PolynomialWindow narrow(config, narrow_source);
  check(
    wide.storage_bytes() - narrow.storage_bytes() == (14 - 3) * 3 * sizeof(double),
    "Joint count changed window storage beyond the final-state cache");

  auto prepared = curve(true);
  cp::AdmittedPointStream admitted(3, prepared.point_segments(), prepared.duration());
  ci::PointSegmentView first{}, published{}, segment{};
  check(
    prepared.point_segment(0, first) && admitted.append(first, false), "Initial segment failed");
  check(admitted.point_segment(0, published), "Published segment missing");
  cp::PolynomialWindow progressive(configuration(), admitted);
  const auto prefix = progressive.step({8, 16});
  check(prefix.samples > 0 && !progressive.worker_done(), "Unpublished suffix did not pause work");
  for (std::size_t i = 1; i < prepared.point_segments(); ++i) {
    check(
      prepared.point_segment(i, segment) &&
        admitted.append(segment, i + 1 == prepared.point_segments()),
      "Progressive segment publication failed");
  }
  check(
    admitted.point_segment(0, segment) && segment.coefficients == published.coefficients,
    "Appending source segments invalidated published coefficient addresses");
  double eq[3], ev[3], ea[3], q[3], v[3], a[3];
  check(prepared.sample(.002, {eq, ev, ea, 3}) == ci::SampleStatus::Ok, "Reference sample failed");
  // The builder curve may now be released: admitted owns its immutable segment storage.
  prepared = {};
  prefill(progressive);
  check(
    progressive.take_seconds(.002, {q, v, a, 3}) == cp::WindowPlayback::Sample && same(q, eq, 3) &&
      same(v, ev, 3) && same(a, ea, 3),
    "Progressive windows referenced the released preparation curve");
}
void concurrent_owners()
{
  ci::PointTrajectory input{3, {0, .05}, {0, 0, 0, .01, .02, .03}, {0, 0, 0, 0, 0, 0}, {}};
  const auto original = ci::PreparedTrajectory::cubic(input, .1, limits);
  auto config = configuration();
  config.high_water = 8;
  cp::PolynomialWindow window(config, original);
  std::atomic<bool> okay{true}, stop{false};
  std::atomic<std::size_t> producer_allocations{0};
  std::thread producer([&] {
    allocations = 0;
    track_allocations = true;
    for (unsigned tries = 0; tries < 1'000'000 && !stop.load() && !window.worker_done(); ++tries) {
      const auto report = window.step({3, 5});
      if (report.samples > 3 || report.credits > 5 || report.errors) {
        okay.store(false);
        break;
      }
      std::this_thread::yield();
    }
    producer_allocations.store(allocations);
    track_allocations = false;
  });
  double q[3], v[3], a[3], eq[3], ev[3], ea[3];
  allocations = 0;
  track_allocations = true;
  for (unsigned tick = 0; tick <= 200; ++tick) {
    const double time = tick == 200 ? .05 : static_cast<double>(tick) * .00025;
    cp::WindowPlayback status = cp::WindowPlayback::Starved;
    for (unsigned tries = 0; tries < 100'000 && status == cp::WindowPlayback::Starved; ++tries) {
      status = window.take_seconds(time, {q, v, a, 3});
      if (status == cp::WindowPlayback::Starved) {
        std::this_thread::yield();
      }
    }
    original.sample(time, {eq, ev, ea, 3});
    if (
      status != cp::WindowPlayback::Sample || !same(q, eq, 3) || !same(v, ev, 3) ||
      !same(a, ea, 3)) {
      okay.store(false);
      break;
    }
  }
  const auto consumer_allocations = allocations;
  track_allocations = false;
  stop.store(true);
  producer.join();
  check(
    okay.load() && producer_allocations.load() == 0 && consumer_allocations == 0,
    "Concurrent SPSC publication changed state or allocated");
}
void adaptive_buffer_occupancy()
{
  ci::PointTrajectory input{3, {0, 20}, std::vector<double>(6), std::vector<double>(6), {}};
  const auto source = ci::PreparedTrajectory::cubic(input, 20, limits);
  auto config = configuration();
  config.high_water = config.capacity;
  config.discard_budget = config.capacity;
  cp::PolynomialWindow window(config, source);
  check(window.step({8, 32}).samples == 8, "Empty buffer did not receive eight windows");
  check(window.step({8, 32}).samples == 8, "Startup fill was not bounded per round");
  for (unsigned band = 1; band < 8; ++band) {
    const std::size_t threshold = static_cast<std::size_t>(band) * 1024;
    for (unsigned rounds = 0; window.ready_count() < threshold; ++rounds) {
      check(rounds < 1500, "Adaptive refill stopped before the next buffer band");
      const auto report = window.step({8, 32});
      check(report.samples <= 8 && report.credits <= 32 && !report.errors, "Refill exceeded N/B");
    }
    check(
      window.step({8, 32}).samples == 8 - band,
      "Queued window occupancy did not reduce the production budget");
  }
  for (unsigned rounds = 0; window.ready_count() < window.capacity(); ++rounds) {
    check(rounds < 1500 && window.step({8, 32}).samples == 1, "Final buffer band did not fill");
  }
  const auto full = window.step({8, 32});
  check(full.samples == 0 && full.credits == 0, "Full buffer performed production work");
  double q[3], v[3], a[3];
  check(
    window.take_seconds(1.025, {q, v, a, 3}) == cp::WindowPlayback::Sample, "Buffer drain failed");
  check(window.step({8, 32}).samples == 2, "Consumption did not restore the next production band");

  // Half-millisecond windows still occupy one slot each. Production must follow
  // occupancy even when queued coverage is less than the startup time target.
  config.max_window_seconds = .0005;
  cp::PolynomialWindow short_windows(config, source);
  check(short_windows.step({8192, 9000}).samples == 8192, "Cannot fill short-window fixture");
  check(
    short_windows.take_seconds(.5125, {q, v, a, 3}) == cp::WindowPlayback::Sample,
    "Cannot consume short-window fixture");
  check(
    short_windows.step({8, 32}).samples == 2,
    "Short-window production followed time instead of occupied slots");

  config.first_time_seconds = 10;
  cp::PolynomialWindow future(config, source);
  check(
    future.take_seconds(0, {q, v, a, 3}) == cp::WindowPlayback::Waiting,
    "Future source did not wait for its first interval");
  check(future.step({8, 32}).samples == 8, "Future start delay was counted as playable coverage");
}
int main()
{
  try {
    boundaries_and_clocks();
    budgets_and_failures();
    allocation_and_reuse();
    compact_storage_and_progressive_source();
    concurrent_owners();
    adaptive_buffer_occupancy();
    std::cout
      << "PASS: bit-exact cubic/quintic windows, fractional knots/origin/end, 999/1001 us clocks, "
         "N/B/high-water/discard bounds, compact 14-axis storage, 8192-block wrap, immutable "
         "source lifetime, progressive publication and allocation-free SPSC owners\n";
  } catch (const std::exception & error) {
    track_allocations = false;
    std::cerr << error.what() << '\n';
    return 1;
  }
}
