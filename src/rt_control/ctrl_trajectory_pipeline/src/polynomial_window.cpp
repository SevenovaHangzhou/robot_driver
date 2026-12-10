#include "ctrl_trajectory_pipeline/polynomial_window.hpp"
#include "ctrl_trajectory_pipeline/pipeline/spsc_ring.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ctrl_trajectory_pipeline
{
namespace ci = ctrl_trajectory_interpolation;
namespace tp = trajectory_pipeline;
namespace
{
static_assert(std::atomic<double>::is_always_lock_free);
struct Descriptor
{
  WindowInfo info;
  const std::array<double, 6> * coefficients;
};
void require(bool valid, const char * message)
{
  if (!valid) {
    throw std::invalid_argument(message);
  }
}
std::size_t multiply(std::size_t count, std::size_t bytes)
{
  require(
    bytes == 0 || count <= std::numeric_limits<std::size_t>::max() / bytes,
    "Polynomial window storage overflows");
  return count * bytes;
}
std::size_t add(std::size_t a, std::size_t b)
{
  require(b <= std::numeric_limits<std::size_t>::max() - a, "Polynomial window storage overflows");
  return a + b;
}
PolynomialWindowConfiguration checked(PolynomialWindowConfiguration c)
{
  constexpr auto block = tp::storage_block_points;
  require(c.joints > 0 && c.capacity > 0, "Polynomial window storage dimensions must be positive");
  c.capacity = multiply(add(c.capacity, block - 1) / block, block);
  require(
    c.high_water > 0 && c.high_water <= c.capacity,
    "Polynomial window high water must fit preallocated storage");
  require(
    c.discard_budget <= c.capacity,
    "Discard budget must not exceed the preallocated window capacity");
  require(
    std::isfinite(c.max_window_seconds) && c.max_window_seconds > 0 && c.max_window_seconds <= .001,
    "Polynomial windows must be positive and no longer than one millisecond");
  require(
    std::isfinite(c.first_time_seconds) && c.first_time_seconds >= 0 && c.origin_ns >= 0,
    "Invalid polynomial window origin or first source time");
  require(
    std::isfinite(c.minimum_ready_seconds) && c.minimum_ready_seconds >= 0,
    "Invalid polynomial window ready horizon");
  multiply(c.capacity, sizeof(Descriptor));
  multiply(c.joints, 3 * sizeof(double));
  return c;
}
bool valid_output(ci::StateView output, std::size_t joints) noexcept
{
  return output.joints == joints && output.positions && output.velocities && output.accelerations;
}
}  // namespace

struct PolynomialWindow::Impl
{
  Impl(
    PolynomialWindowConfiguration configuration, std::size_t joints, std::size_t segments,
    double duration)
  : config(checked(configuration)),
    ready(config.capacity),
    final_q(config.joints),
    final_v(config.joints),
    final_a(config.joints),
    segment_count(segments),
    source_duration(duration),
    cursor(config.first_time_seconds),
    ready_until(config.first_time_seconds),
    consumer_time(config.first_time_seconds)
  {
    require(
      joints == config.joints && segment_count > 0 && config.first_time_seconds < source_duration,
      "Source must be a matching point curve with a remaining interval");
  }
  Impl(PolynomialWindowConfiguration configuration, const ci::PreparedTrajectory & prepared)
  : Impl(configuration, prepared.joints(), prepared.point_segments(), prepared.duration())
  {
    source = &prepared;
    require(
      prepared.sample(
        source_duration, {final_q.data(), final_v.data(), final_a.data(), config.joints}) ==
        ci::SampleStatus::Ok,
      "Cannot evaluate polynomial source endpoint");
    final_state_ready.store(true, std::memory_order_relaxed);
    // Locate the initial original segment once, outside the producer/RT path.
    std::size_t low = 0, high = segment_count;
    while (low < high) {
      const auto middle = low + (high - low) / 2;
      ci::PointSegmentView view{};
      require(prepared.point_segment(middle, view), "Cannot read source segment");
      if (view.end_seconds <= config.first_time_seconds) {
        low = middle + 1;
      } else {
        high = middle;
      }
    }
    segment = low;
  }
  Impl(PolynomialWindowConfiguration configuration, const AdmittedPointStream & admitted)
  : Impl(configuration, admitted.joints(), admitted.point_segments(), admitted.duration())
  {
    stream = &admitted;
    require(!stream->failed(), "Cannot use a failed admitted source");
  }
  PolynomialWindowConfiguration config;
  const ci::PreparedTrajectory * source{};
  const AdmittedPointStream * stream{};
  tp::SpscRing<Descriptor> ready;
  std::vector<double> final_q, final_v, final_a;
  std::size_t segment_count{}, segment{};
  double source_duration{}, cursor;
  ci::PointSegmentView source_segment{};
  bool loaded{};
  std::atomic<bool> done{false}, error{false}, final_state_ready{false};
  std::atomic<double> ready_until, consumer_time;
  // Only the consumer reads/writes these two fields.
  bool seen_time{};
  double previous_time{};
};

std::size_t PolynomialWindow::estimated_storage_bytes(PolynomialWindowConfiguration c)
{
  c = checked(c);
  auto bytes = add(sizeof(Impl), multiply(c.capacity, sizeof(Descriptor)));
  return add(bytes, multiply(c.joints, 3 * sizeof(double)));
}
PolynomialWindow::PolynomialWindow(
  PolynomialWindowConfiguration c, const ci::PreparedTrajectory & source)
{
  // Validate the total storage budget arithmetic before any payload allocation.
  estimated_storage_bytes(c);
  impl_ = std::make_unique<Impl>(c, source);
}
PolynomialWindow::PolynomialWindow(
  PolynomialWindowConfiguration c, const AdmittedPointStream & source)
{
  estimated_storage_bytes(c);
  impl_ = std::make_unique<Impl>(c, source);
}
PolynomialWindow::~PolynomialWindow() = default;

tp::WorkReport PolynomialWindow::step(tp::WorkBudget budget) noexcept
{
  auto & p = *impl_;
  tp::WorkReport report;
  if (p.error.load(std::memory_order_relaxed) || source_failed()) {
    p.error.store(true, std::memory_order_release);
    report.errors = 1;
    return report;
  }
  const auto samples = budget.sample_limit(p.ready.producer_size());
  const auto target = std::min(
    duration(), p.consumer_time.load(std::memory_order_acquire) + p.config.minimum_ready_seconds);
  const auto roundoff = 8 * std::numeric_limits<double>::epsilon() * std::max(1., target);
  while (report.samples < samples && report.credits < budget.work_units &&
         !p.done.load(std::memory_order_relaxed) && p.ready.producer_size() < p.config.capacity &&
         (p.ready.producer_size() < p.config.high_water || p.cursor + roundoff < target)) {
    ++report.credits;
    if (!p.loaded) {
      const bool found = p.stream ? p.stream->point_segment(p.segment, p.source_segment)
                                  : p.source->point_segment(p.segment, p.source_segment);
      if (!found && p.stream && !p.stream->failed()) break;
      // A stream can be staged before the requested starting segment is published.
      // Skipping an elapsed segment still consumes one bounded lookup credit.
      if (found && p.stream && p.cursor >= p.source_segment.end_seconds) {
        ++p.segment;
        continue;
      }
      if (
        !found || p.source_segment.joints != p.config.joints ||
        p.cursor < p.source_segment.begin_seconds || p.cursor >= p.source_segment.end_seconds) {
        p.error.store(true, std::memory_order_release);
        ++report.errors;
        break;
      }
      if (p.stream && p.segment + 1 == p.segment_count) {
        if (
          p.stream->sample(
            p.source_segment.end_seconds, {p.final_q.data(), p.final_v.data(), p.final_a.data(),
                                           p.config.joints}) != ci::SampleStatus::Ok) {
          p.error.store(true, std::memory_order_release);
          ++report.errors;
          break;
        }
        // Publish the immutable endpoint before any final window can be consumed.
        p.final_state_ready.store(true, std::memory_order_release);
      }
      p.loaded = true;
      continue;
    }
    double end = std::min(p.cursor + p.config.max_window_seconds, p.source_segment.end_seconds);
    if (end - p.cursor > p.config.max_window_seconds) {
      end = std::nextafter(end, p.cursor);
    }
    if (!(end > p.cursor)) {
      p.error.store(true, std::memory_order_release);
      ++report.errors;
      break;
    }
    const bool final = p.segment + 1 == p.segment_count && end == p.source_segment.end_seconds;
    const Descriptor next{
      {p.cursor, end, p.source_segment.begin_seconds, p.source_segment.end_seconds, final},
      p.source_segment.coefficients};
    if (!p.ready.push(next)) {
      // With one producer and the high-water check this means a broken owner contract.
      p.error.store(true, std::memory_order_release);
      ++report.errors;
      break;
    }
    p.ready_until.store(end, std::memory_order_release);
    p.cursor = end;
    ++report.samples;
    if (end == p.source_segment.end_seconds) {
      ++p.segment;
      p.loaded = false;
      if (final) {
        p.done.store(true, std::memory_order_release);
      }
    }
  }
  return report;
}

WindowPlayback PolynomialWindow::take_at_ns(std::int64_t now_ns, ci::StateView output) noexcept
{
  if (now_ns < 0) {
    return WindowPlayback::InvalidTime;
  }
  // Subtract integers before conversion: a large ROS epoch does not erase a
  // fractional millisecond offset. Both operands are nonnegative int64 values.
  return take_seconds(static_cast<double>(now_ns - impl_->config.origin_ns) * 1e-9, output);
}
WindowPlayback PolynomialWindow::take_seconds(double seconds, ci::StateView output) noexcept
{
  auto & p = *impl_;
  if (!valid_output(output, p.config.joints)) {
    return WindowPlayback::InvalidOutput;
  }
  if (!std::isfinite(seconds)) {
    return WindowPlayback::InvalidTime;
  }
  if (p.seen_time && seconds < p.previous_time) {
    return WindowPlayback::ClockBackward;
  }
  p.seen_time = true;
  p.previous_time = seconds;
  p.consumer_time.store(seconds, std::memory_order_release);
  if (p.error.load(std::memory_order_acquire) || source_failed()) {
    return WindowPlayback::WorkerError;
  }
  if (seconds < p.config.first_time_seconds) {
    return WindowPlayback::Waiting;
  }
  std::size_t discarded = 0;
  while (true) {
    const auto * window = p.ready.front();
    if (!window) {
      return WindowPlayback::Starved;
    }
    const auto & info = window->info;
    if (seconds < info.begin_seconds) {
      return WindowPlayback::Waiting;
    }
    if (info.final && seconds > info.end_seconds) {
      return WindowPlayback::AfterEnd;
    }
    if (seconds < info.end_seconds || (info.final && seconds == info.end_seconds)) {
      const auto status = ci::sample_point_segment(
        {info.source_begin_seconds, info.source_end_seconds, window->coefficients, p.config.joints},
        seconds, output);
      return status == ci::SampleStatus::Ok ? WindowPlayback::Sample
                                            : WindowPlayback::NumericalFailure;
    }
    if (discarded == p.config.discard_budget) {
      return WindowPlayback::DiscardBudgetExceeded;
    }
    p.ready.pop();
    ++discarded;
  }
}
bool PolynomialWindow::copy_final(ci::StateView output) const noexcept
{
  const auto & p = *impl_;
  if (
    !valid_output(output, p.config.joints) || source_failed() ||
    !p.final_state_ready.load(std::memory_order_acquire)) {
    return false;
  }
  std::copy(p.final_q.begin(), p.final_q.end(), output.positions);
  std::copy(p.final_v.begin(), p.final_v.end(), output.velocities);
  std::copy(p.final_a.begin(), p.final_a.end(), output.accelerations);
  return true;
}
bool PolynomialWindow::front_window(WindowInfo & output) const noexcept
{
  const auto * next = impl_->ready.front();
  if (!next) {
    return false;
  }
  output = next->info;
  return true;
}
std::size_t PolynomialWindow::ready_count() const noexcept
{
  return impl_->ready.consumer_size();
}
std::size_t PolynomialWindow::producer_ready_count() const noexcept
{
  return impl_->ready.producer_size();
}
std::size_t PolynomialWindow::capacity() const noexcept
{
  return impl_->config.capacity;
}
double PolynomialWindow::first_time_seconds() const noexcept
{
  return impl_->config.first_time_seconds;
}
double PolynomialWindow::duration() const noexcept
{
  return impl_->stream ? impl_->stream->duration() : impl_->source_duration;
}
double PolynomialWindow::ready_until_seconds() const noexcept
{
  return impl_->ready_until.load(std::memory_order_acquire);
}
bool PolynomialWindow::worker_done() const noexcept
{
  return impl_->done.load(std::memory_order_acquire);
}
bool PolynomialWindow::source_complete() const noexcept
{
  return !impl_->stream || impl_->stream->complete();
}
bool PolynomialWindow::source_failed() const noexcept
{
  return impl_->stream && impl_->stream->failed();
}
double PolynomialWindow::admitted_until_seconds() const noexcept
{
  return impl_->stream ? impl_->stream->published_until() : impl_->source_duration;
}
std::size_t PolynomialWindow::storage_bytes() const noexcept
{
  const auto & p = *impl_;
  return sizeof(Impl) + p.ready.capacity() * sizeof(Descriptor) +
         (p.final_q.capacity() + p.final_v.capacity() + p.final_a.capacity()) * sizeof(double);
}
}  // namespace ctrl_trajectory_pipeline
