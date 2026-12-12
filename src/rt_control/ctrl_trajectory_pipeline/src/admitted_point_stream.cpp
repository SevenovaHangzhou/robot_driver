#include "ctrl_trajectory_pipeline/admitted_point_stream.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ctrl_trajectory_pipeline
{
namespace ci = ctrl_trajectory_interpolation;
namespace
{
std::size_t checked_product(std::size_t a, std::size_t b)
{
  if (b && a > std::numeric_limits<std::size_t>::max() / b)
    throw std::invalid_argument("Admitted stream storage overflow");
  return a * b;
}
std::size_t checked_add(std::size_t a, std::size_t b)
{
  if (b > std::numeric_limits<std::size_t>::max() - a)
    throw std::invalid_argument("Admitted stream storage overflow");
  return a + b;
}
}  // namespace
struct AdmittedPointStream::Impl
{
  static_assert(std::atomic<std::size_t>::is_always_lock_free);
  struct Interval
  {
    double begin, end;
  };
  std::size_t joints;
  double duration;
  std::vector<Interval> intervals;
  std::vector<std::array<double, 6>> coefficients;
  std::atomic<std::size_t> published{0};
  std::atomic<bool> failed{false};
  Impl(std::size_t axes, std::size_t segments, double seconds)
  : joints(axes), duration(seconds), intervals(segments), coefficients(axes * segments)
  {
  }
};
std::size_t AdmittedPointStream::estimated_storage_bytes(std::size_t joints, std::size_t segments)
{
  if (!joints || !segments) throw std::invalid_argument("Empty admitted stream dimensions");
  return checked_add(
    checked_add(sizeof(Impl), checked_product(segments, sizeof(Impl::Interval))),
    checked_product(checked_product(joints, segments), sizeof(std::array<double, 6>)));
}
AdmittedPointStream::AdmittedPointStream(std::size_t joints, std::size_t segments, double duration)
{
  estimated_storage_bytes(joints, segments);
  if (!std::isfinite(duration) || duration <= 0)
    throw std::invalid_argument("Invalid admitted stream duration");
  impl_ = std::make_unique<Impl>(joints, segments, duration);
}
AdmittedPointStream::~AdmittedPointStream() = default;
bool AdmittedPointStream::append(ci::PointSegmentView view, bool final) noexcept
{
  auto & p = *impl_;
  const auto index = p.published.load(std::memory_order_relaxed);
  if (p.failed.load(std::memory_order_acquire)) return false;
  // The owner may declare duration through an integer-nanosecond metadata field.
  // Keep the admitted polynomial endpoint exact after the final publication.
  const double duration_roundoff =
    .5e-9 + 8 * std::numeric_limits<double>::epsilon() * std::max(1., std::abs(p.duration));
  if (
    index >= p.intervals.size() || view.joints != p.joints || !view.coefficients ||
    !std::isfinite(view.begin_seconds) || !std::isfinite(view.end_seconds) ||
    view.begin_seconds != (index ? p.intervals[index - 1].end : 0.) ||
    view.end_seconds <= view.begin_seconds || view.end_seconds > p.duration + duration_roundoff ||
    final != (index + 1 == p.intervals.size()) ||
    (final ? std::abs(view.end_seconds - p.duration) > duration_roundoff
           : view.end_seconds >= p.duration + duration_roundoff)) {
    fail();
    return false;
  }
  for (std::size_t j = 0; j < p.joints; ++j)
    for (double value : view.coefficients[j])
      if (!std::isfinite(value)) {
        fail();
        return false;
      }
  std::copy_n(view.coefficients, p.joints, p.coefficients.data() + index * p.joints);
  p.intervals[index] = {view.begin_seconds, view.end_seconds};
  p.published.store(index + 1, std::memory_order_release);
  return true;
}
void AdmittedPointStream::fail() noexcept
{
  impl_->failed.store(true, std::memory_order_release);
}
bool AdmittedPointStream::failed() const noexcept
{
  return impl_->failed.load(std::memory_order_acquire);
}
bool AdmittedPointStream::complete() const noexcept
{
  return !failed() && impl_->published.load(std::memory_order_acquire) == impl_->intervals.size();
}
bool AdmittedPointStream::point_segment(
  std::size_t index, ci::PointSegmentView & view) const noexcept
{
  const auto & p = *impl_;
  if (failed() || index >= p.published.load(std::memory_order_acquire)) return false;
  const auto & span = p.intervals[index];
  view = {span.begin, span.end, p.coefficients.data() + index * p.joints, p.joints};
  return true;
}
ci::SampleStatus AdmittedPointStream::sample(double seconds, ci::StateView output) const noexcept
{
  const auto & p = *impl_;
  if (!std::isfinite(seconds)) return ci::SampleStatus::InvalidTime;
  if (seconds < 0 || seconds > duration()) return ci::SampleStatus::OutsideDomain;
  if (output.joints != p.joints || !output.positions || !output.velocities || !output.accelerations)
    return ci::SampleStatus::InvalidOutput;
  const auto count = p.published.load(std::memory_order_acquire);
  if (failed() || !count || (seconds >= p.intervals[count - 1].end && count < p.intervals.size()))
    return ci::SampleStatus::NotPrepared;
  std::size_t low = 0, high = count;
  while (low < high) {
    const auto middle = low + (high - low) / 2;
    if (p.intervals[middle].end <= seconds)
      low = middle + 1;
    else
      high = middle;
  }
  const auto index = std::min(low, count - 1);
  const auto & span = p.intervals[index];
  return ci::sample_point_segment(
    {span.begin, span.end, p.coefficients.data() + index * p.joints, p.joints}, seconds, output);
}
std::size_t AdmittedPointStream::joints() const noexcept
{
  return impl_->joints;
}
std::size_t AdmittedPointStream::point_segments() const noexcept
{
  return impl_->intervals.size();
}
double AdmittedPointStream::duration() const noexcept
{
  return impl_->published.load(std::memory_order_acquire) == impl_->intervals.size()
           ? impl_->intervals.back().end
           : impl_->duration;
}
double AdmittedPointStream::published_until() const noexcept
{
  const auto count = impl_->published.load(std::memory_order_acquire);
  return count ? impl_->intervals[count - 1].end : 0.;
}
std::size_t AdmittedPointStream::storage_bytes() const noexcept
{
  return sizeof(Impl) + impl_->intervals.capacity() * sizeof(Impl::Interval) +
         impl_->coefficients.capacity() * sizeof(std::array<double, 6>);
}
}  // namespace ctrl_trajectory_pipeline
