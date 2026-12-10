#include "ctrl_rolling_trajectory/rolling_queued_source.hpp"

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <thread>
#include <vector>

namespace rt = ctrl_rolling_trajectory;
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
rt::TrajectoryImage image(std::uint64_t generation, std::uint64_t begin = 0)
{
  rt::TrajectoryImage result;
  result.generation = generation;
  result.point_count = 4;
  result.points.resize(result.point_count);
  result.final = true;
  const std::uint64_t offsets[]{0, 1'333'333, 7'777'777, 25'000'123};
  const double q[]{0, 1, .5, 2}, v[]{0, .001, -.0002, 0};
  for (std::size_t p = 0; p < 4; ++p) {
    result.points[p].time_ns = begin + offsets[p];
    for (std::size_t axis = 0; axis < rt::kAxisCount; ++axis) {
      result.points[p].positions[axis] = q[p] * static_cast<double>(axis + 1) * .00001;
      result.points[p].velocities[axis] = v[p] * static_cast<double>(axis + 1);
    }
  }
  return result;
}
bool near(const rt::JointPoint & a, const rt::JointPoint & b)
{
  if (a.time_ns != b.time_ns) {
    return false;
  }
  for (std::size_t j = 0; j < rt::kAxisCount; ++j) {
    if (
      std::abs(a.positions[j] - b.positions[j]) > 1e-12 ||
      std::abs(a.velocities[j] - b.velocities[j]) > 1e-10 ||
      std::abs(a.accelerations[j] - b.accelerations[j]) >
        1e-7 * std::max(1.0, std::abs(b.accelerations[j]))) {
      return false;
    }
  }
  return true;
}
void fill(rt::RollingQueuedSource & source)
{
  for (unsigned tries = 0; tries < 1000 && !source.candidateStatus().worker_done; ++tries) {
    const auto report = source.step({3, 5});
    check(
      report.samples <= 3 && report.credits <= 5 && report.errors == 0,
      "Rolling source exceeded N/B");
  }
  check(source.candidateStatus().worker_done, "Candidate did not prefill");
}
void compare(
  rt::RollingQueuedSource & source, const rt::TrajectoryImage & original, std::uint64_t time)
{
  rt::JointPoint actual, expected;
  rt::MonotonicTrajectoryCursor cursor;
  check(
    rt::RollingQueuedSource::sample(&source, original, time, cursor, actual),
    "Queued Rolling sample failed");
  check(
    rt::sampleTrajectoryImage(original, time, expected) && near(actual, expected),
    "Queued Rolling differs from original cubic");
  check(
    cursor.initialized && cursor.generation == original.generation && cursor.last_time_ns == time,
    "Queued source lost cursor identity");
}
void lifecycle_and_identity()
{
  rt::RollingQueuedSource source({8192, 64, 16});
  auto first = image(1);
  check(source.prepareCandidate(7, first, 0), "Initial candidate rejected");
  auto status = source.candidateStatus();
  check(
    status.exists && status.epoch == 7 && status.generation == 1 && !status.worker_done &&
      status.ready_until_ns == 0 && status.source_until_ns == 25'000'123,
    "Candidate horizons mixed");
  check(
    !source.commitCandidate() && !source.prepareCandidate(7, image(2), 0),
    "Unprepared candidate committed or replaced");
  fill(source);
  check(
    source.candidateStatus().ready_until_ns == 25'000'123 && source.commitCandidate(),
    "Prefilled candidate not committed");
  source.setRtSession(7);
  compare(source, first, 0);
  source.endRtCycle();
  check(
    source.activeStatus().generation == 1 && source.activeStatus().source_until_ns == 25'000'123,
    "Active source identity missing");

  auto replacement = image(2);
  replacement.points.back().positions[0] += .00001;
  check(source.prepareCandidate(7, replacement, 999'000), "Replacement candidate rejected");
  fill(source);
  check(source.commitCandidate(), "Replacement commit failed");
  // A real caller publishes the replacement image before this collect.
  source.collect();
  source.endRtCycle();
  source.step({0, 4});
  source.collect();
  compare(source, first, 999'000);  // old generation is still the RT active source
  compare(source, replacement, 2'000'000);
  source.endRtCycle();
  const auto retirement = source.step({0, 4});
  check(
    retirement.retired >= 1 && retirement.credits <= 4,
    "Producer did not acknowledge old RT source");
  source.collect();
  rt::JointPoint desired;
  desired.time_ns = 42;
  rt::MonotonicTrajectoryCursor cursor;
  check(
    !rt::RollingQueuedSource::sample(&source, first, 2'001'000, cursor, desired) &&
      desired.time_ns == 42,
    "Retired generation remained selectable or failure changed output");
  check(!source.prepareCandidate(7, first, 2'000'000), "Generation replay accepted");

  check(source.prepareCandidate(7, image(3), 2'000'000), "Cancel test candidate rejected");
  source.step({1, 2});
  source.cancelCandidate();
  check(!source.candidateStatus().exists, "Canceled candidate still visible");
  source.step({0, 4});
  source.collect();
  check(
    source.prepareCandidate(7, image(3), 2'000'000), "Canceled generation could not be retried");
  source.cancelCandidate();
  source.step({0, 4});
  source.collect();

  auto shifted = image(1, 9'876'543'210);
  source.setRtSession(8);
  source.endRtCycle();
  check(
    !rt::RollingQueuedSource::sample(&source, replacement, 3'000'000, cursor, desired),
    "Previous session generation accepted");
  check(
    source.prepareCandidate(8, shifted, shifted.points[0].time_ns + 123),
    "Shifted session image rejected");
  fill(source);
  check(source.commitCandidate(), "New session commit failed");
  compare(source, shifted, shifted.points[0].time_ns + 999'123);
  compare(source, shifted, shifted.points[1].time_ns);
  check(
    source.activeStatus().epoch == 8 &&
      source.activeStatus().source_until_ns == shifted.points[3].time_ns,
    "Shifted source time was not restored");
}
void latest_before_first_and_bounded_slots()
{
  rt::RollingQueuedSource source({8192, 64, 16});
  source.setRtSession(9);
  for (std::uint64_t generation = 1; generation <= 20; ++generation) {
    check(
      source.prepareCandidate(9, image(generation), 0),
      "Latest-before-first exhausted retired slots");
    fill(source);
    check(source.commitCandidate(), "Latest-before-first commit failed");
    source.collect();
    source.endRtCycle();
    source.step({0, 4});
    source.collect();
  }
  compare(source, image(20), 0);
  check(source.activeStatus().generation == 20, "First sample did not use latest accepted source");
  rt::RollingQueuedSource bounded({8192, 64, 16});
  bounded.setRtSession(10);
  for (std::uint64_t generation = 1; generation <= 4; ++generation) {
    check(bounded.prepareCandidate(10, image(generation), 0), "Four-slot capacity lost a slot");
    fill(bounded);
    check(bounded.commitCandidate(), "Four-slot commit failed");
    bounded.collect();  // no RT acknowledgement yet
  }
  check(
    !bounded.prepareCandidate(10, image(5), 0),
    "Busy slots were overwritten without RT acknowledgement");
  bounded.endRtCycle();
  bounded.step({0, 4});
  bounded.collect();
  check(bounded.prepareCandidate(10, image(5), 0), "Double acknowledgement did not reclaim slots");
  bounded.cancelCandidate();
  bounded.step({0, 4});
  bounded.collect();
  bounded.setRtSession(0);
  bounded.retireAll(true);  // update excluded by this test's single thread
  bounded.step({0, 4});
  bounded.collect();
  check(
    bounded.prepareCandidate(11, image(1), 0),
    "Quiescent lifecycle retirement prevented reactivation");
}
void replacement_progress_with_large_buffer()
{
  rt::RollingQueuedSource source({8192, 8192, 16});
  auto first = image(1);
  first.point_count = 2;
  first.points[1].time_ns = 600'000'000;
  check(source.prepareCandidate(12, first, 0), "Long active source rejected");
  check(source.step({8, 32}).samples == 8, "Initial production did not use its round budget");
  check(source.commitCandidate(), "Initial buffered source did not commit");
  source.setRtSession(12);
  compare(source, first, 0);
  source.endRtCycle();

  auto replacement = first;
  replacement.generation = 2;
  check(source.prepareCandidate(12, replacement, 0), "Replacement source rejected");
  bool bounded = true;
  allocations = 0;
  track_allocations = true;
  for (unsigned round = 0; round < 2; ++round) {
    const auto before = source.activeStatus().ready_until_ns;
    const auto report = source.step({8, 32});
    bounded = bounded && report.samples <= 8 && report.credits <= 32 && report.errors == 0 &&
              source.activeStatus().ready_until_ns > before &&
              source.candidateStatus().ready_until_ns >= (round + 1U) * 3'999'999U;
  }
  track_allocations = false;
  check(
    bounded && allocations == 0 && !source.activeStatus().worker_done,
    "An active source consumed the replacement budget or production exceeded N/B");
  check(source.commitCandidate(), "Fairly prepared replacement did not commit");
  source.collect();
  compare(source, first, 999'000);
  compare(source, replacement, 2'000'000);
  source.endRtCycle();
  check(source.step({0, 4}).retired == 1, "Retirement stalled with zero sample budget");
  source.collect();
}
void validation_and_allocations()
{
  rt::RollingQueuedSource source({8192, 64, 16});
  auto bad = image(1);
  bad.point_count = 1;
  check(!source.prepareCandidate(1, bad, 0), "Single-point image accepted");
  bad = image(1);
  bad.points[1].time_ns = 0;
  check(!source.prepareCandidate(1, bad, 0), "Duplicate image time accepted");
  bad = image(1);
  bad.points[2].positions[0] = NAN;
  check(!source.prepareCandidate(1, bad, 0), "Nonfinite image accepted");
  bad = image(1);
  check(
    !source.prepareCandidate(0, bad, 0) && !source.prepareCandidate(1, bad, bad.points[3].time_ns),
    "Invalid epoch or empty suffix accepted");
  check(source.prepareCandidate(1, bad, 0), "Valid source rejected after failures");
  fill(source);
  check(source.commitCandidate(), "Allocation-test commit failed");
  source.setRtSession(1);
  rt::MonotonicTrajectoryCursor cursor;
  rt::JointPoint point, expected;
  bool okay = true;
  allocations = 0;
  track_allocations = true;
  for (std::uint64_t time = 0; time <= 25'000'000; time += 250'000) {
    const auto report = source.step({3, 5});
    const bool sampled = rt::RollingQueuedSource::sample(&source, bad, time, cursor, point);
    rt::sampleTrajectoryImage(bad, time, expected);
    source.endRtCycle();
    const auto view = source.activeStatus();
    okay = okay && report.samples <= 3 && report.credits <= 5 && sampled && near(point, expected) &&
           view.exists && view.generation == 1;
  }
  okay =
    okay && rt::RollingQueuedSource::sample(&source, bad, bad.points[3].time_ns, cursor, point);
  source.endRtCycle();
  track_allocations = false;
  check(okay && allocations == 0, "Rolling producer or RT sampling allocated or changed the curve");
}
void concurrent_retirement()
{
  rt::RollingQueuedSource source({8192, 16, 16});
  std::vector<rt::TrajectoryImage> images;
  for (std::uint64_t generation = 1; generation <= 30; ++generation) {
    images.push_back(image(generation));
  }
  std::atomic<std::uint64_t> published{0}, sampled{0};
  std::atomic<bool> stop{false}, okay{true};
  std::atomic<std::size_t> worker_allocations{0}, rt_allocations{0};
  std::thread worker([&] {
    allocations = 0;
    track_allocations = true;
    while (!stop.load()) {
      const auto report = source.step({3, 5});
      if (report.samples > 3 || report.credits > 5 || report.errors) {
        okay.store(false);
      }
      std::this_thread::yield();
    }
    worker_allocations.store(allocations);
    track_allocations = false;
  });
  std::thread consumer([&] {
    source.setRtSession(20);
    rt::MonotonicTrajectoryCursor cursor;
    rt::JointPoint desired;
    allocations = 0;
    track_allocations = true;
    while (!stop.load()) {
      const auto generation = published.load(std::memory_order_acquire);
      if (generation != 0) {
        if (!rt::RollingQueuedSource::sample(
              &source, images[static_cast<std::size_t>(generation - 1)], 0, cursor, desired)) {
          okay.store(false);
        } else {
          sampled.store(generation, std::memory_order_release);
        }
      }
      source.endRtCycle();
      std::this_thread::yield();
    }
    rt_allocations.store(allocations);
    track_allocations = false;
  });
  bool prepared_all = true;
  for (const auto & next : images) {
    bool prepared = false;
    for (unsigned tries = 0; tries < 100'000 && !prepared && okay.load(); ++tries) {
      prepared = source.prepareCandidate(20, next, 0);
      if (!prepared) {
        source.collect();
        std::this_thread::yield();
      }
    }
    if (!prepared) {
      prepared_all = false;
      break;
    }
    for (unsigned tries = 0; tries < 100'000 && source.candidateStatus().ready_until_ns == 0;
         ++tries) {
      std::this_thread::yield();
    }
    if (!source.commitCandidate()) {
      prepared_all = false;
      break;
    }
    published.store(next.generation, std::memory_order_release);
    source.collect();
  }
  for (unsigned tries = 0;
       tries < 100'000 && sampled.load() != images.back().generation && okay.load(); ++tries) {
    source.collect();
    std::this_thread::yield();
  }
  stop.store(true);
  worker.join();
  consumer.join();
  check(
    prepared_all && okay.load() && sampled.load() == 30 && worker_allocations.load() == 0 &&
      rt_allocations.load() == 0,
    "Concurrent admission/producer/RT retirement lost a published source or allocated");
}
int main()
{
  try {
    lifecycle_and_identity();
    latest_before_first_and_bounded_slots();
    replacement_progress_with_large_buffer();
    validation_and_allocations();
    concurrent_retirement();
    std::cout
      << "PASS: four-slot Rolling source, exact cubic/non-grid time, independent ready horizon, "
         "latest-before-first, epoch/generation, bounded credits, dual retirement and "
         "allocation-free concurrent owners\n";
  } catch (const std::exception & error) {
    track_allocations = false;
    std::cerr << error.what() << '\n';
    return 1;
  }
}
