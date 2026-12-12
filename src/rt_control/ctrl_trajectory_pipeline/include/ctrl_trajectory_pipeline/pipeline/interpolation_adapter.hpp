#pragma once
#include "algorithms.hpp"
#include "ctrl_trajectory_interpolation/trajectory.hpp"

namespace trajectory_pipeline
{
namespace ci = ctrl_trajectory_interpolation;

// Local input type only; a public ROS message must be registered separately.
struct TimeOptInput final : InputPayload
{
  ci::TimeOptTrajectory function;
  std::string_view format() const noexcept override { return "timeopt/cubic-function"; }
};

template <std::size_t Axes>
class LibraryPrepared final : public PreparedTrajectory<Axes>
{
public:
  explicit LibraryPrepared(ci::PreparedTrajectory prepared)
  : LibraryPrepared(std::make_shared<const ci::PreparedTrajectory>(std::move(prepared)))
  {
  }
  explicit LibraryPrepared(std::shared_ptr<const ci::PreparedTrajectory> prepared)
  : prepared_(std::move(prepared))
  {
    if (!prepared_) throw std::invalid_argument("empty prepared trajectory");
    if (prepared_->joints() != Axes)
      throw std::invalid_argument("prepared joint count does not match execution group");
    // TimeOpt duration is continuous seconds; quantize identity to nearest ns,
    // but always evaluate the final point at the exact library endpoint.
    const long double ns = std::round(static_cast<long double>(prepared_->duration()) * 1e9L);
    if (!std::isfinite(ns) || ns < 1 || ns >= static_cast<long double>(UINT64_MAX))
      throw std::invalid_argument("duration cannot be represented in integer nanoseconds");
    duration_ns_ = static_cast<std::uint64_t>(ns);
  }
  std::uint64_t duration_ns() const noexcept override { return duration_ns_; }
  std::size_t retained_bytes() const noexcept override
  {
    return sizeof(*this) + prepared_->storage_bytes();
  }
  AlgorithmStep advance(std::uint64_t offset_ns, Sample<Axes> & output) noexcept override
  {
    const double seconds =
      offset_ns == duration_ns_ ? prepared_->duration() : static_cast<double>(offset_ns) * 1e-9;
    const auto status =
      prepared_->sample(seconds, {output.q.data(), output.v.data(), output.a.data(), Axes});
    return status == ci::SampleStatus::Ok ? AlgorithmStep::sample : AlgorithmStep::error;
  }

private:
  std::shared_ptr<const ci::PreparedTrajectory> prepared_;
  std::uint64_t duration_ns_{};
};

template <std::size_t Axes>
class QuinticLibraryFactory final : public AlgorithmFactory<Axes>
{
public:
  QuinticLibraryFactory(ci::ResourceLimits limits, double max_interval_seconds)
  : limits_(limits), max_interval_seconds_(max_interval_seconds)
  {
  }
  std::string_view input_format() const noexcept override { return "waypoints/qva"; }
  std::unique_ptr<PreparedTrajectory<Axes>> prepare(
    std::unique_ptr<InputPayload> input) const override
  {
    const auto * source = dynamic_cast<const Waypoints<Axes> *>(input.get());
    if (!source || source->points().size() > limits_.max_points || Axes > limits_.max_joints)
      throw std::invalid_argument("quintic input type or resource budget mismatch");
    ci::PointTrajectory points{Axes, {}, {}, {}, {}};
    const auto count = source->points().size();
    if (count > std::numeric_limits<std::size_t>::max() / Axes)
      throw std::invalid_argument("quintic point storage overflow");
    points.times.reserve(count);
    points.positions.reserve(count * Axes);
    points.velocities.reserve(count * Axes);
    points.accelerations.reserve(count * Axes);
    for (const auto & point : source->points()) {
      points.times.push_back(static_cast<double>(point.offset_ns) * 1e-9);
      points.positions.insert(points.positions.end(), point.q.begin(), point.q.end());
      points.velocities.insert(points.velocities.end(), point.v.begin(), point.v.end());
      points.accelerations.insert(points.accelerations.end(), point.a.begin(), point.a.end());
    }
    return std::make_unique<LibraryPrepared<Axes>>(
      ci::PreparedTrajectory::quintic(points, max_interval_seconds_, limits_));
  }

private:
  const ci::ResourceLimits limits_;
  const double max_interval_seconds_;
};

template <std::size_t Axes>
class TimeOptLibraryFactory final : public AlgorithmFactory<Axes>
{
public:
  explicit TimeOptLibraryFactory(ci::ResourceLimits limits) : limits_(limits) {}
  std::string_view input_format() const noexcept override { return "timeopt/cubic-function"; }
  std::unique_ptr<PreparedTrajectory<Axes>> prepare(
    std::unique_ptr<InputPayload> input) const override
  {
    const auto * source = dynamic_cast<const TimeOptInput *>(input.get());
    if (!source || source->function.path.dimensions != Axes)
      throw std::invalid_argument("TimeOpt input type or joint count mismatch");
    return std::make_unique<LibraryPrepared<Axes>>(
      ci::PreparedTrajectory::timeopt(source->function, limits_));
  }

private:
  const ci::ResourceLimits limits_;
};
}  // namespace trajectory_pipeline
