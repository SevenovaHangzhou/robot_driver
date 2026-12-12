#pragma once
#include "hermite.hpp"
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>

namespace trajectory_pipeline
{

// One worker owns each prepared algorithm. advance() performs ONE bounded work
// unit, allocates/frees nothing and never blocks; it may yield progress without
// producing a sample. The caller repeats the same offset until sample or error.
// Destruction always happens on the non-RT reclaim side.
template <std::size_t Axes>
class PreparedTrajectory
{
public:
  virtual ~PreparedTrajectory() = default;
  virtual std::uint64_t duration_ns() const noexcept = 0;
  virtual std::size_t retained_bytes() const noexcept = 0;
  virtual AlgorithmStep advance(std::uint64_t offset_ns, Sample<Axes> & output) noexcept = 0;
};

template <std::size_t Axes>
class AlgorithmFactory
{
public:
  virtual ~AlgorithmFactory() = default;
  virtual std::string_view input_format() const noexcept = 0;
  // Non-RT preparation: validate the owned input and allocate immutable storage.
  virtual std::unique_ptr<PreparedTrajectory<Axes>> prepare(
    std::unique_ptr<InputPayload>) const = 0;
};

template <std::size_t Axes, unsigned Degree>
class PreparedHermite final : public PreparedTrajectory<Axes>
{
public:
  explicit PreparedHermite(std::unique_ptr<Waypoints<Axes>> points) : points_(std::move(points)) {}
  std::uint64_t duration_ns() const noexcept override { return points_->points().back().offset_ns; }
  std::size_t retained_bytes() const noexcept override
  {
    return sizeof(*this) + sizeof(Waypoints<Axes>) + points_->capacity() * sizeof(Knot<Axes>);
  }
  AlgorithmStep advance(std::uint64_t offset_ns, Sample<Axes> & output) noexcept override
  {
    const auto & points = points_->points();
    if (index_ + 2 < points.size() && offset_ns >= points[index_ + 1].offset_ns) {
      ++index_;
      prepared_ = false;
      return AlgorithmStep::progress;
    }
    if (!prepared_) {
      evaluator_.prepare(points[index_], points[index_ + 1]);
      prepared_ = true;
      return AlgorithmStep::progress;
    }
    evaluator_.evaluate(offset_ns, output);
    return AlgorithmStep::sample;
  }

private:
  std::unique_ptr<Waypoints<Axes>> points_;
  HermiteEvaluator<Axes, Degree> evaluator_;
  std::size_t index_{};
  bool prepared_{};
};

template <std::size_t Axes, unsigned Degree>
class HermiteFactory final : public AlgorithmFactory<Axes>
{
public:
  std::string_view input_format() const noexcept override { return "waypoints/qva"; }
  std::unique_ptr<PreparedTrajectory<Axes>> prepare(
    std::unique_ptr<InputPayload> payload) const override
  {
    auto * waypoints = dynamic_cast<Waypoints<Axes> *>(payload.get());
    if (!waypoints) throw std::invalid_argument("Hermite payload type mismatch");
    const auto & points = waypoints->points();
    if (points.size() < 2 || points.front().offset_ns != 0)
      throw std::invalid_argument("expected at least two waypoints starting at zero");
    for (std::size_t k = 0; k < points.size(); ++k) {
      if (k && points[k].offset_ns <= points[k - 1].offset_ns)
        throw std::invalid_argument("waypoint times must increase");
      for (std::size_t j = 0; j < Axes; ++j)
        if (
          !std::isfinite(points[k].q[j]) || !std::isfinite(points[k].v[j]) ||
          !std::isfinite(points[k].a[j]))
          throw std::invalid_argument("nonfinite waypoint");
    }
    payload.release();
    return std::make_unique<PreparedHermite<Axes, Degree>>(
      std::unique_ptr<Waypoints<Axes>>(waypoints));
  }
};

// Build routes before starting callers; after freeze(), concurrent prepare()
// calls are permitted. Factories must not mutate shared state in prepare().
template <std::size_t Axes>
class InputRouter
{
public:
  void add_algorithm(std::string name, std::unique_ptr<AlgorithmFactory<Axes>> factory)
  {
    require_mutable();
    if (
      !factory || name.empty() || !algorithms_.emplace(std::move(name), std::move(factory)).second)
      throw std::invalid_argument("invalid or duplicate algorithm");
  }
  void add_route(std::string input, std::string algorithm)
  {
    require_mutable();
    if (
      !algorithms_.count(algorithm) || input.empty() ||
      !routes_.emplace(std::move(input), std::move(algorithm)).second)
      throw std::invalid_argument("invalid or duplicate input route");
  }
  void freeze() noexcept { frozen_ = true; }
  std::unique_ptr<PreparedTrajectory<Axes>> prepare(
    const std::string & input, std::unique_ptr<InputPayload> payload) const
  {
    if (!frozen_) throw std::logic_error("freeze routing before use");
    const auto route = routes_.find(input);
    if (route == routes_.end()) throw std::invalid_argument("unknown input route");
    const auto & factory = *algorithms_.at(route->second);
    if (!payload || payload->format() != factory.input_format())
      throw std::invalid_argument("input format does not match algorithm");
    return factory.prepare(std::move(payload));
  }

private:
  void require_mutable() const
  {
    if (frozen_) throw std::logic_error("cannot change active input routing");
  }
  std::unordered_map<std::string, std::unique_ptr<AlgorithmFactory<Axes>>> algorithms_;
  std::unordered_map<std::string, std::string> routes_;
  bool frozen_{};
};
}  // namespace trajectory_pipeline
