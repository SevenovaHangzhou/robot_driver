#pragma once
#include "interpolation_adapter.hpp"
#include <algorithm>

namespace trajectory_pipeline
{
// Non-RT mapping of a complete execution group. Partial/unknown/duplicate axes
// are rejected; unit conversion is owned by the public input contract.
template <std::size_t Axes>
std::array<std::size_t, Axes> joint_mapping(
  const std::vector<std::string> & source, const std::array<std::string, Axes> & expected)
{
  if (source.size() != Axes) throw std::invalid_argument("incomplete joint group");
  std::array<std::size_t, Axes> mapping{};
  for (std::size_t j = 0; j < Axes; ++j) {
    if (
      expected[j].empty() || std::count(expected.begin(), expected.end(), expected[j]) != 1 ||
      std::count(source.begin(), source.end(), expected[j]) != 1)
      throw std::invalid_argument("missing, unknown or duplicate joint name");
    mapping[j] = static_cast<std::size_t>(
      std::find(source.begin(), source.end(), expected[j]) - source.begin());
  }
  return mapping;
}

template <std::size_t Axes>
std::unique_ptr<Waypoints<Axes>> map_points(
  const Waypoints<Axes> & points, const std::vector<std::string> & names,
  const std::array<std::string, Axes> & expected)
{
  const auto mapping = joint_mapping(names, expected);
  auto result = std::make_unique<Waypoints<Axes>>(points.points().size());
  for (const auto & point : points.points()) {
    Knot<Axes> mapped;
    mapped.offset_ns = point.offset_ns;
    for (std::size_t j = 0; j < Axes; ++j) {
      mapped.q[j] = point.q[mapping[j]];
      mapped.v[j] = point.v[mapping[j]];
      mapped.a[j] = point.a[mapping[j]];
    }
    result->append(mapped);
  }
  return result;
}

template <std::size_t Axes>
std::unique_ptr<TimeOptInput> map_timeopt(
  ci::TimeOptTrajectory function, const std::vector<std::string> & names,
  const std::array<std::string, Axes> & expected)
{
  const auto mapping = joint_mapping(names, expected);
  if (function.path.dimensions != Axes || function.path.coefficients.size() % Axes)
    throw std::invalid_argument("path coefficients do not match joint names");
  auto & values = function.path.coefficients;
  for (std::size_t i = 0; i < values.size(); i += Axes) {
    std::array<double, Axes> row{};
    for (std::size_t j = 0; j < Axes; ++j) row[j] = values[i + mapping[j]];
    std::copy(row.begin(), row.end(), values.begin() + static_cast<std::ptrdiff_t>(i));
  }
  auto result = std::make_unique<TimeOptInput>();
  result->function = std::move(function);
  return result;
}
}  // namespace trajectory_pipeline
