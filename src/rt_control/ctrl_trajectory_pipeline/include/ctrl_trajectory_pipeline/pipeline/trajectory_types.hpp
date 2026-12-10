#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace trajectory_pipeline
{
inline constexpr std::size_t storage_block_points = 8192;

template <std::size_t Axes>
struct Knot
{
  std::uint64_t offset_ns{};
  std::array<double, Axes> q{}, v{}, a{};
};

template <std::size_t Axes>
struct Sample
{
  std::uint64_t generation{}, due_ns{};
  std::array<double, Axes> q{}, v{}, a{};
  bool final{}, algorithm_error{};
};

// A future upstream function format derives its own payload here. No wire
// schema or TimeOpt-specific representation is part of the pipeline core.
struct InputPayload
{
  virtual ~InputPayload() = default;
  virtual std::string_view format() const noexcept = 0;
};

template <std::size_t Axes>
class Waypoints final : public InputPayload
{
public:
  explicit Waypoints(std::size_t expected_points = storage_block_points)
  {
    reserve(expected_points);
  }
  std::string_view format() const noexcept override { return "waypoints/qva"; }
  void reserve(std::size_t count)
  {
    count = count < storage_block_points ? storage_block_points : count;
    if (count > std::numeric_limits<std::size_t>::max() - storage_block_points + 1)
      throw std::length_error("point capacity overflow");
    const auto capacity =
      ((count + storage_block_points - 1) / storage_block_points) * storage_block_points;
    if (capacity > points_.capacity()) points_.reserve(capacity);
  }
  void append(const Knot<Axes> & point)
  {
    if (points_.size() == points_.capacity()) reserve(points_.size() + 1);
    points_.push_back(point);
  }
  std::size_t capacity() const noexcept { return points_.capacity(); }
  const std::vector<Knot<Axes>> & points() const noexcept { return points_; }

private:
  std::vector<Knot<Axes>> points_;
};

// samples limits completed all-axis points; work_units also limits segment
// traversal/preparation, activation, retirement and failed evaluations.
struct WorkBudget
{
  std::size_t samples{}, work_units{};
  // Zero uses this outer call's samples. Child budgets preserve that nominal cap.
  std::size_t nominal_samples{};

  WorkBudget remaining(std::size_t used_samples, std::size_t used_work) const noexcept
  {
    return {
      used_samples < samples ? samples - used_samples : 0,
      used_work < work_units ? work_units - used_work : 0,
      nominal_samples ? nominal_samples : samples};
  }

  WorkBudget share(std::size_t producers) const noexcept
  {
    const auto nominal = nominal_samples ? nominal_samples : samples;
    if (!producers) return {0, 0, nominal};
    // Division with upward rounding without overflowing samples/work_units.
    return {
      samples / producers + static_cast<std::size_t>(samples % producers != 0),
      work_units / producers + static_cast<std::size_t>(work_units % producers != 0), nominal};
  }

  // Reduce the nominal production cap by one for each 1024 occupied ready slots.
  // Playback startup still checks actual time coverage independently.
  std::size_t sample_limit(std::size_t ready_windows) const noexcept
  {
    const auto nominal = nominal_samples ? nominal_samples : samples;
    const auto reduction = ready_windows / 1024;
    if (reduction >= nominal) return 0;
    return std::min(samples, nominal - reduction);
  }
};
struct WorkReport
{
  std::size_t credits{}, samples{}, retired{}, errors{};
};
enum class AlgorithmStep { progress, sample, error };
enum class Playback {
  sample,
  waiting,
  empty,
  cancelled,
  late,
  discard_budget_exhausted,
  algorithm_error
};
enum class Admission { accepted, full, memory_budget, closed, invalid_task, time_overlap };
struct Receipt
{
  Admission status{Admission::invalid_task};
  std::uint64_t generation{};
  explicit operator bool() const noexcept { return status == Admission::accepted; }
};

template <std::size_t Axes>
bool finite(const Sample<Axes> & value) noexcept
{
  for (std::size_t j = 0; j < Axes; ++j)
    if (!std::isfinite(value.q[j]) || !std::isfinite(value.v[j]) || !std::isfinite(value.a[j]))
      return false;
  return true;
}
}  // namespace trajectory_pipeline
