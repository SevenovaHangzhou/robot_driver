#include "ctrl_trajectory_pipeline/admitted_point_stream.hpp"
#include "ctrl_trajectory_pipeline/polynomial_window.hpp"
#include "ctrl_trajectory_pipeline/window_executor.hpp"
#include "pipeline/allocation_probe.hpp"
#include <atomic>
#include <cmath>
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
struct Output
{
  double q[2]{}, v[2]{}, a[2]{};
  ci::StateView view() { return {q, v, a, 2}; }
};
ci::PreparedTrajectory curve(std::size_t segments, double interval)
{
  ci::PointTrajectory points{2, {}, {}, {}, {}};
  for (std::size_t i = 0; i <= segments; ++i) {
    const double t = static_cast<double>(i) * interval;
    points.times.push_back(t);
    points.positions.insert(points.positions.end(), {t * t * t, 2 * t * t * t});
    points.velocities.insert(points.velocities.end(), {3 * t * t, 6 * t * t});
  }
  return ci::PreparedTrajectory::cubic(points, interval * 1.01, {2, segments + 1, 0, 0});
}
std::shared_ptr<cp::AdmittedPointStream> stream(const ci::PreparedTrajectory & source)
{
  return std::make_shared<cp::AdmittedPointStream>(
    source.joints(), source.point_segments(), source.duration());
}
void append(
  cp::AdmittedPointStream & destination, const ci::PreparedTrajectory & source, std::size_t i)
{
  ci::PointSegmentView view{};
  CHECK(source.point_segment(i, view));
  CHECK(destination.append(view, i + 1 == source.point_segments()));
}
cp::PolynomialWindowConfiguration window_config()
{
  return {2, 8192, 64, 64, .001, 0, 0};
}
cp::WindowExecutorConfiguration executor_config()
{
  return {2, 8192, 64, 64, .001, 2 * ms, 32 * 1024 * 1024, 1024, 2 * ms};
}
cp::WindowStageRequest request(
  std::shared_ptr<cp::AdmittedPointStream> source, std::uint64_t id = 1, std::uint64_t base = 0)
{
  cp::WindowStageRequest r;
  r.request_id = id;
  r.base_request_id = base;
  r.session_id = 1;
  r.commit_deadline_ns = 100 * ms;
  r.admitted_stream = std::move(source);
  return r;
}
template <class F>
void rejects(F f)
{
  try {
    f();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Invalid stream dimensions accepted");
}
void source_contract()
{
  cp::AdmittedPointStream source(2, 2, .02);
  CHECK(source.storage_bytes() <= cp::AdmittedPointStream::estimated_storage_bytes(2, 2));
  CHECK(source.joints() == 2 && source.point_segments() == 2 && source.duration() == .02);
  CHECK(source.published_until() == 0 && !source.complete() && !source.failed());
  Output out;
  CHECK(source.sample(0, out.view()) == ci::SampleStatus::NotPrepared);
  std::array<double, 6> coeff[2]{{1, 0, 0, 0, 0, 0}, {2, 0, 0, 0, 0, 0}};
  CHECK(source.append({0, .01, coeff, 2}, false));
  coeff[0][0] = 3;
  CHECK(source.sample(.005, out.view()) == ci::SampleStatus::Ok && out.q[0] == 1);
  CHECK(source.sample(.01, out.view()) == ci::SampleStatus::NotPrepared);
  ci::PointSegmentView unpublished{};
  CHECK(!source.point_segment(1, unpublished));
  CHECK(source.append({.01, .02, coeff, 2}, true));
  CHECK(source.complete() && source.published_until() == .02);
  CHECK(source.sample(.01, out.view()) == ci::SampleStatus::Ok && out.q[0] == 3);
  CHECK(source.sample(.02, out.view()) == ci::SampleStatus::Ok && out.q[0] == 3);
  CHECK(source.sample(.021, out.view()) == ci::SampleStatus::OutsideDomain);
  CHECK(
    source.sample(std::numeric_limits<double>::quiet_NaN(), out.view()) ==
    ci::SampleStatus::InvalidTime);
  source.fail();
  CHECK(source.failed() && !source.complete() && !source.point_segment(0, unpublished));
  CHECK(source.sample(0, out.view()) == ci::SampleStatus::NotPrepared);
  rejects([] { cp::AdmittedPointStream bad(0, 1, 1); });
  rejects([] { cp::AdmittedPointStream bad(2, 0, 1); });
  rejects([] { cp::AdmittedPointStream bad(2, 1, 0); });
  rejects([] {
    cp::AdmittedPointStream::estimated_storage_bytes(std::numeric_limits<std::size_t>::max(), 2);
  });
  for (unsigned failure = 0; failure < 5; ++failure) {
    cp::AdmittedPointStream invalid(2, 2, .02);
    auto bad = ci::PointSegmentView{0, .01, coeff, 2};
    if (failure == 0) bad.begin_seconds = .001;
    if (failure == 1) bad.end_seconds = .03;
    if (failure == 2) bad.joints = 1;
    if (failure == 3) coeff[0][0] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!invalid.append(bad, failure == 4));
    CHECK(invalid.failed() && invalid.published_until() == 0);
    coeff[0][0] = 3;
  }
  cp::AdmittedPointStream missing_final(2, 1, .01);
  CHECK(!missing_final.append({0, .01, coeff, 2}, false) && missing_final.failed());
  for (double offset : {-.4e-9, .4e-9}) {
    cp::AdmittedPointStream rounded(2, 1, .01);
    CHECK(rounded.append({0, .01 + offset, coeff, 2}, true));
    CHECK(rounded.duration() == .01 + offset);
    CHECK(rounded.sample(rounded.duration(), out.view()) == ci::SampleStatus::Ok);
  }
}
void progressive_window()
{
  auto source = curve(4, .01);
  auto admitted = stream(source);
  cp::PolynomialWindow window(window_config(), *admitted);
  Output out;
  auto report = window.step({3, 4});
  CHECK(report.errors == 0 && report.samples == 0 && report.credits <= 4);
  CHECK(!window.copy_final(out.view()) && !window.worker_done());
  append(*admitted, source, 0);
  for (unsigned i = 0; i < 10; ++i) {
    report = window.step({3, 4});
    CHECK(report.samples <= 3 && report.credits <= 4 && report.errors == 0);
  }
  CHECK(window.take_seconds(.009, out.view()) == cp::WindowPlayback::Sample);
  CHECK(window.take_seconds(.01, out.view()) == cp::WindowPlayback::Starved);
  CHECK(!window.worker_done() && !window.copy_final(out.view()));
  append(*admitted, source, 1);
  CHECK(window.step({32, 64}).errors == 0);
  CHECK(window.take_seconds(.01, out.view()) == cp::WindowPlayback::Sample);
  CHECK(std::abs(out.q[1] - 2 * .01 * .01 * .01) < 1e-14);
  append(*admitted, source, 2);
  append(*admitted, source, 3);
  CHECK(!window.copy_final(out.view()));
  CHECK(window.step({64, 128}).errors == 0 && window.worker_done());
  CHECK(window.take_seconds(.04, out.view()) == cp::WindowPlayback::Sample);
  CHECK(window.copy_final(out.view()) && std::abs(out.q[1] - 2 * .04 * .04 * .04) < 1e-14);
  CHECK(window.take_seconds(.041, out.view()) == cp::WindowPlayback::AfterEnd);
  admitted->fail();
  CHECK(window.take_seconds(.042, out.view()) == cp::WindowPlayback::WorkerError);
  CHECK(!window.copy_final(out.view()) && window.step({0, 0}).errors == 1);

  auto late = stream(source);
  auto cfg = window_config();
  cfg.first_time_seconds = .015;
  cp::PolynomialWindow suffix(cfg, *late);
  append(*late, source, 0);
  CHECK(suffix.step({1, 1}).credits == 1 && suffix.ready_count() == 0);
  CHECK(suffix.step({1, 1}).errors == 0 && suffix.ready_count() == 0);
  append(*late, source, 1);
  CHECK(suffix.step({1, 2}).samples == 1);
  CHECK(suffix.take_seconds(.015, out.view()) == cp::WindowPlayback::Sample);

  auto final_source = curve(1, .01);
  auto final_stream = stream(final_source);
  append(*final_stream, final_source, 0);
  cp::PolynomialWindow final_window(window_config(), *final_stream);
  CHECK(final_window.step({1, 1}).samples == 0);
  // The endpoint is synchronized before publishing even the first final-segment
  // window; reading it must not depend on a later worker_done publication.
  CHECK(!final_window.worker_done() && final_window.copy_final(out.view()));
  CHECK(std::abs(out.q[1] - 2 * .01 * .01 * .01) < 1e-14);
}
void time_prefill_and_guard()
{
  // More short original segments than high_water are needed for the time horizon.
  auto source = curve(60, .0001);
  auto admitted = stream(source);
  for (std::size_t i = 0; i < 40; ++i) append(*admitted, source, i);
  auto config = executor_config();
  config.window_high_water = 2;
  cp::WindowExecutor executor(config);
  executor.reset_session(1);
  CHECK(executor.stage(request(admitted)).code == cp::WindowStageCode::Staged);
  auto report = executor.step({100, 200});
  CHECK(report.errors == 0 && report.samples > 2 && report.samples <= 100 && report.credits <= 200);
  Output out;
  const auto initial = executor.take(0, out.view());
  CHECK(initial.switched && initial.status == cp::WindowTakeStatus::Sample);
  CHECK(initial.ready_until_seconds + 1e-14 >= .002 && initial.admitted_until_seconds == .004);
  // Start with one further allowed update interval as well as the 2 ms reserve.
  CHECK(executor.take(0, out.view()).status == cp::WindowTakeStatus::Sample);
  CHECK(executor.take(2 * ms, out.view()).status == cp::WindowTakeStatus::Sample);
  CHECK(executor.take(2 * ms + 1, out.view()).status == cp::WindowTakeStatus::Fault);

  cp::WindowExecutor refill(config);
  refill.reset_session(1);
  CHECK(refill.stage(request(admitted)).code == cp::WindowStageCode::Staged);
  refill.step({100, 200});
  CHECK(refill.take(0, out.view()).status == cp::WindowTakeStatus::Sample);
  // New demand is visible to the producer even when the current ring has high_water entries.
  CHECK(refill.take(0, out.view()).ready_until_seconds <= .004 + 1e-14);
  for (std::size_t i = 40; i < 60; ++i) append(*admitted, source, i);
  refill.step({100, 200});
  for (std::int64_t now = ms; now <= 6 * ms; now += ms) {
    refill.step({100, 200});
    const auto result = refill.take(now, out.view());
    CHECK(
      result.status ==
      (now == 6 * ms ? cp::WindowTakeStatus::Terminal : cp::WindowTakeStatus::Sample));
  }
  CHECK(refill.take(7 * ms, out.view()).status == cp::WindowTakeStatus::Holding);

  // Completing admission cannot bypass a stalled window producer's reserve.
  auto all_admitted = stream(source);
  for (std::size_t i = 0; i < source.point_segments(); ++i) append(*all_admitted, source, i);
  cp::WindowExecutor stalled(config);
  stalled.reset_session(1);
  CHECK(stalled.stage(request(all_admitted)).code == cp::WindowStageCode::Staged);
  stalled.step({100, 200});
  CHECK(stalled.take(0, out.view()).status == cp::WindowTakeStatus::Sample);
  CHECK(stalled.take(2 * ms, out.view()).status == cp::WindowTakeStatus::Sample);
  CHECK(stalled.take(2 * ms + 1, out.view()).status == cp::WindowTakeStatus::Fault);

  auto long_source = curve(400, .0005);
  auto prefix = stream(long_source);
  for (std::size_t i = 0; i < 300; ++i) append(*prefix, long_source, i);
  auto long_config = executor_config();
  long_config.prefill_ns = 128 * ms;
  long_config.window_high_water = 64;
  cp::WindowExecutor time_buffer(long_config);
  time_buffer.reset_session(1);
  auto timed = request(prefix);
  timed.origin_ns = 500123;
  CHECK(time_buffer.stage(std::move(timed)).code == cp::WindowStageCode::Staged);
  CHECK(time_buffer.step({64, 128}).samples == 64);
  CHECK(time_buffer.take(500123, out.view()).status == cp::WindowTakeStatus::Waiting);
  time_buffer.step({1024, 2048});
  const auto started = time_buffer.take(500123, out.view());
  CHECK(started.status == cp::WindowTakeStatus::Sample && started.switched);
  CHECK(started.ready_until_seconds + 1e-14 >= .128 && !prefix->complete());
}
void pending_failure_and_budget()
{
  auto source = curve(4, .01);
  auto complete = stream(source);
  for (std::size_t i = 0; i < 4; ++i) append(*complete, source, i);
  cp::WindowExecutor executor(executor_config());
  executor.reset_session(1);
  auto initial = request(complete);
  CHECK(executor.stage(initial).code == cp::WindowStageCode::Staged);
  executor.step({64, 128});
  Output out;
  CHECK(executor.take(0, out.view()).status == cp::WindowTakeStatus::Sample);
  auto failing = stream(source);
  append(*failing, source, 0);
  CHECK(executor.stage(request(failing, 2, 1)).code == cp::WindowStageCode::Staged);
  failing->fail();  // No worker call: RT must reject this pending version directly.
  auto result = executor.take(ms, out.view());
  CHECK(
    result.status == cp::WindowTakeStatus::Sample && result.request_id == 1 && !result.switched);
  cp::WindowEvent event{};
  bool rejected = false;
  while (executor.try_event(event))
    rejected = rejected || (event.request_id == 2 && event.kind == cp::WindowEventKind::Rejected &&
                            event.reason == cp::WindowEventReason::WorkerFailure);
  CHECK(rejected);
  complete->fail();
  CHECK(executor.take(2 * ms, out.view()).status == cp::WindowTakeStatus::Fault);

  cp::WindowExecutor charged(executor_config());
  charged.reset_session(1);
  const auto fixed = charged.retained_bytes();
  auto budget_source = stream(source);
  auto ambiguous = request(budget_source);
  ambiguous.trajectory = std::make_shared<const ci::PreparedTrajectory>(curve(4, .01));
  CHECK(charged.stage(std::move(ambiguous)).code == cp::WindowStageCode::Invalid);
  CHECK(charged.stage(request(budget_source)).code == cp::WindowStageCode::Staged);
  CHECK(
    charged.retained_bytes() >=
    fixed + budget_source->storage_bytes() + sizeof(cp::AdmittedPointStream));
  auto config = executor_config();
  config.max_retained_bytes = charged.retained_bytes() - 1;
  cp::WindowExecutor too_small(config);
  too_small.reset_session(1);
  CHECK(too_small.stage(request(budget_source)).code == cp::WindowStageCode::BudgetExceeded);
}
void no_rt_allocations()
{
  auto source = curve(40, .005);
  auto admitted = stream(source);
  for (std::size_t i = 0; i < 8; ++i) append(*admitted, source, i);
  cp::WindowExecutor executor(executor_config());
  executor.reset_session(1);
  CHECK(executor.stage(request(admitted)).code == cp::WindowStageCode::Staged);
  Output out;
  bool okay = true;
  allocations = releases = 0;
  audited = true;
  for (std::int64_t t = 0; t <= 200; ++t) {
    if (t > 0 && t <= 160 && t % 5 == 0) {
      ci::PointSegmentView view{};
      const auto index = static_cast<std::size_t>(t / 5) + 7;
      okay = okay && source.point_segment(index, view) && admitted->append(view, index + 1 == 40);
    }
    const auto work = executor.step({8, 16});
    okay = okay && work.samples <= 8 && work.credits <= 16 && work.errors == 0;
    const auto result = executor.take(t * ms, out.view());
    okay = okay && result.status ==
                     (t == 200 ? cp::WindowTakeStatus::Terminal : cp::WindowTakeStatus::Sample);
  }
  executor.cancel();
  executor.step({0, 0});
  audited = false;
  CHECK(okay && allocations == 0 && releases == 0);
  CHECK(executor.reclaim() == 1);
}
void concurrent_publication()
{
  auto source = curve(600, .0002);
  auto admitted = stream(source);
  cp::PolynomialWindow window(window_config(), *admitted);
  std::atomic<bool> publisher_done{false}, worker_done{false}, good{true};
  std::thread publisher([&] {
    for (std::size_t i = 0; i < 600; ++i) {
      ci::PointSegmentView view{};
      if (!source.point_segment(i, view) || !admitted->append(view, i + 1 == 600)) good = false;
      if (i % 7 == 0) std::this_thread::yield();
    }
    publisher_done = true;
  });
  std::thread worker([&] {
    while (!window.worker_done()) {
      const auto report = window.step({7, 11});
      if (report.errors || report.samples > 7 || report.credits > 11) {
        good = false;
        break;
      }
      std::this_thread::yield();
    }
    worker_done = true;
  });
  Output out;
  allocations = releases = 0;
  audited = true;
  for (std::size_t i = 0; i < 600; ++i) {
    const double t = (static_cast<double>(i) + .5) * .0002;
    while (window.ready_until_seconds() < t && !worker_done.load()) std::this_thread::yield();
    if (
      window.take_seconds(t, out.view()) != cp::WindowPlayback::Sample ||
      std::abs(out.q[1] - 2 * t * t * t) > 1e-12)
      good = false;
  }
  audited = false;
  publisher.join();
  worker.join();
  CHECK(publisher_done && worker_done && good && allocations == 0 && releases == 0);
  CHECK(window.take_seconds(source.duration(), out.view()) == cp::WindowPlayback::Sample);
}
int main()
{
  try {
    source_contract();
    progressive_window();
    time_prefill_and_guard();
    pending_failure_and_budget();
    no_rt_allocations();
    concurrent_publication();
    std::cout << "PASS: admitted prefix publication, true endpoint, time prefill, reserve guard, "
                 "isolated failure, budgets and zero RT allocations\n";
  } catch (const std::exception & error) {
    audited = false;
    std::cerr << error.what() << '\n';
    return 1;
  }
}
