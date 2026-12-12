#include "ctrl_trajectory_interpolation/trajectory.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <thread>
#include <vector>

namespace ci = ctrl_trajectory_interpolation;
thread_local bool track_allocations = false;
thread_local std::size_t allocations = 0;
void * operator new(std::size_t n)
{
  if (track_allocations) {
    ++allocations;
  }
  if (void * p = std::malloc(n == 0 ? 1 : n)) {
    return p;
  }
  throw std::bad_alloc();
}
void * operator new[](std::size_t n)
{
  return ::operator new(n);
}
void operator delete(void * p) noexcept
{
  std::free(p);
}
void operator delete[](void * p) noexcept
{
  std::free(p);
}
void operator delete(void * p, std::size_t) noexcept
{
  std::free(p);
}
void operator delete[](void * p, std::size_t) noexcept
{
  std::free(p);
}

void check(bool ok)
{
  if (!ok) {
    throw std::runtime_error("Contract check failed");
  }
}
void near(double value, double expected, double tolerance = 1e-9)
{
  check(std::isfinite(value) && std::abs(value - expected) < tolerance);
}
template <class F>
void rejects(F f)
{
  try {
    f();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Invalid input was accepted");
}
const ci::ResourceLimits limits{32, 1000, 1000, 2000};
ci::TimeOptTrajectory native()
{
  return {
    {1, {0, 0, 0, 0, 1, 1, 1, 1}, {0, 0, 0, 1}},
    {1, {0, 0, 0, 0, 1, 1, 1, 1}, {4, 4, 4, 4}},
    {0, .2, .5, .8, 1},
    1e-11};
}
ci::PointTrajectory points()
{
  ci::PointTrajectory in{2, {0, .01, .02, .025}, {}, {}, {}};
  for (double t : in.times) {
    for (int j = 1; j <= 2; ++j) {
      in.positions.push_back(j * (std::pow(t, 5) - 2 * std::pow(t, 3) + .5 * t * t));
      in.velocities.push_back(j * (5 * std::pow(t, 4) - 6 * t * t + t));
      in.accelerations.push_back(j * (20 * std::pow(t, 3) - 12 * t + 1));
    }
  }
  return in;
}
ci::PointTrajectory cubic_points()
{
  ci::PointTrajectory in{2, {0, .1, .2, .25}, {}, {}, {}};
  for (double t : in.times) {
    for (int j = 1; j <= 2; ++j) {
      in.positions.push_back(j * (t * t * t - 2 * t * t + .5 * t + 1));
      in.velocities.push_back(j * (3 * t * t - 4 * t + .5));
    }
  }
  return in;
}
ci::PointTrajectory linear_points()
{
  return {2, {0, .1, .2, .25}, {1, -1, 1.2, -.6, 1.1, -.2, 1.25, -.1}, {}, {}};
}
void check_point_inputs()
{
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  // Both new entry points use the same temporal, shape and resource contract.
  for (bool cubic : {false, true}) {
    const auto prepare = cubic ? ci::PreparedTrajectory::cubic : ci::PreparedTrajectory::linear;
    const auto valid = cubic ? cubic_points() : linear_points();
    for (double bad_time : {0., -.1, infinity, nan}) {
      rejects([&] {
        auto in = valid;
        in.times[1] = bad_time;
        prepare(in, .1, limits);
      });
    }
    rejects([&] {
      auto in = valid;
      in.times[0] = .01;
      prepare(in, .1, limits);
    });
    rejects([&] {
      auto in = valid;
      in.times.resize(1);
      prepare(in, .1, limits);
    });
    for (double bad_interval : {0., -.1, .09, infinity, nan}) {
      rejects([&] { prepare(valid, bad_interval, limits); });
    }
    rejects([&] {
      auto in = valid;
      in.positions.pop_back();
      prepare(in, .1, limits);
    });
    rejects([&] {
      auto in = valid;
      in.positions[0] = INFINITY;
      prepare(in, .1, limits);
    });
    rejects([&] {
      auto in = valid;
      in.positions[0] = -std::numeric_limits<double>::max();
      in.positions[2] = std::numeric_limits<double>::max();
      prepare(in, .1, limits);
    });
    rejects([&] {
      auto in = valid;
      in.joints = 0;
      prepare(in, .1, limits);
    });
    for (auto small :
         {ci::ResourceLimits{1, 1000, 1000, 2000}, ci::ResourceLimits{32, 3, 1000, 2000}}) {
      rejects([&] { prepare(valid, .1, small); });
    }
    rejects([&] {
      auto in = valid;
      in.accelerations.resize(in.positions.size());
      prepare(in, .1, limits);
    });
    rejects([&] {
      auto in = valid;
      if (cubic) {
        in.velocities.pop_back();
      } else {
        in.velocities.resize(in.positions.size());
      }
      prepare(in, .1, limits);
    });
  }
  rejects([&] {
    auto in = cubic_points();
    in.velocities[0] = NAN;
    ci::PreparedTrajectory::cubic(in, .1, limits);
  });
}
void check_cubic_boundaries()
{
  double q, v, a;
  const ci::StateView view{&q, &v, &a, 1};
  // Equal endpoint positions can hide a position extremum inside a Hermite segment.
  const auto overshoot = ci::PreparedTrajectory::cubic({1, {0, 1}, {0, 0}, {2, -2}, {}}, 1, limits);
  check(overshoot.sample(.5, view) == ci::SampleStatus::Ok);
  near(q, .5);
  near(v, 0);
  near(a, -4);
  // The peak velocity is also internal; endpoint-only admission is insufficient.
  const auto peak_speed = ci::PreparedTrajectory::cubic({1, {0, 1}, {0, 1}, {0, 0}, {}}, 1, limits);
  check(peak_speed.sample(.5, view) == ci::SampleStatus::Ok);
  near(q, .5);
  near(v, 1.5);
  near(a, 0);
  check(peak_speed.sample(0, view) == ci::SampleStatus::Ok);
  near(a, 6);
  check(peak_speed.sample(1, view) == ci::SampleStatus::Ok);
  near(a, -6);
  // q/v are continuous, but an interior knot selects the right acceleration.
  const auto piecewise =
    ci::PreparedTrajectory::cubic({1, {0, 1, 2}, {0, 1, 1}, {1, 1, 2}, {}}, 1, limits);
  check(piecewise.sample(std::nextafter(1., 0.), view) == ci::SampleStatus::Ok);
  near(q, 1);
  near(v, 1);
  near(a, 0);
  check(piecewise.sample(1, view) == ci::SampleStatus::Ok);
  near(q, 1);
  near(v, 1);
  near(a, -8);
  check(piecewise.sample(2, view) == ci::SampleStatus::Ok);
  near(q, 1);
  near(v, 2);
  near(a, 10);
}
void check_extrema()
{
  const auto range_for = [](std::vector<double> coefficients, double duration) {
    const auto value = [&](double t, int order) {
      double result = 0;
      for (std::size_t k = static_cast<std::size_t>(order); k < coefficients.size(); ++k) {
        double multiplier = 1;
        for (int d = 0; d < order; ++d) {
          multiplier *= static_cast<double>(k) - d;
        }
        result += coefficients[k] * multiplier * std::pow(t, static_cast<int>(k) - order);
      }
      return result;
    };
    ci::PointTrajectory input{
      1,
      {0, duration},
      {value(0, 0), value(1, 0)},
      {value(0, 1) / duration, value(1, 1) / duration},
      {value(0, 2) / (duration * duration), value(1, 2) / (duration * duration)}};
    const auto prepared = ci::PreparedTrajectory::quintic(input, duration, limits);
    ci::PointExtrema range{};
    check(prepared.point_segments() == 1 && prepared.point_extrema(0, 0, range));
    check(!prepared.point_extrema(1, 0, range) && !prepared.point_extrema(0, 1, range));
    check(prepared.point_extrema(0, 0, range));
    for (int k = 0; k <= 10000; ++k) {
      const double t = k / 10000.;
      const double q = value(t, 0), v = value(t, 1) / duration;
      const double a = value(t, 2) / (duration * duration);
      const double roundoff = 1e-10 * std::max(1., 1 / (duration * duration));
      check(q >= range.position_min - roundoff && q <= range.position_max + roundoff);
      check(v >= range.velocity_min - roundoff && v <= range.velocity_max + roundoff);
      check(a >= range.acceleration_min - roundoff && a <= range.acceleration_max + roundoff);
    }
    return range;
  };
  // Repeated stationary root at 1/2; endpoint roots; four distinct internal roots.
  const auto repeated = range_for({.0625, -.5, 1.5, -2, 1}, 1);
  near(repeated.position_min, 0);
  near(repeated.position_max, .0625);
  const auto endpoint = range_for({0, 0, 0, 0, 0, 1}, 1);
  near(endpoint.position_min, 0);
  near(endpoint.position_max, 1);
  near(endpoint.velocity_max, 5);
  near(endpoint.acceleration_max, 20);
  range_for({0, .0384, -.2, .4666666666666667, -.5, .2}, 1);
  range_for({0, .0384, -.2, .4666666666666667, -.5, .2}, 1e-4);
  const auto cubic = ci::PreparedTrajectory::cubic({1, {0, 1}, {0, 1}, {0, 0}, {}}, 1, limits);
  ci::PointExtrema range{};
  check(cubic.point_extrema(0, 0, range));
  near(range.velocity_max, 1.5);
  near(range.acceleration_min, -6);
  near(range.acceleration_max, 6);
  const auto quintic =
    ci::PreparedTrajectory::quintic({1, {0, 1}, {0, 1}, {0, 0}, {0, 0}}, 1, limits);
  check(quintic.point_extrema(0, 0, range));
  near(range.velocity_max, 1.875);
  near(range.acceleration_max, 10 / std::sqrt(3.));
  near(range.acceleration_min, -10 / std::sqrt(3.));
  const auto native_curve = ci::PreparedTrajectory::timeopt(native(), limits);
  check(native_curve.point_segments() == 0 && !native_curve.point_extrema(0, 0, range));
  ci::PreparedTrajectory empty;
  check(empty.point_segments() == 0 && !empty.point_extrema(0, 0, range));
  allocations = 0;
  track_allocations = true;
  bool okay = true;
  for (unsigned k = 0; k < 100; ++k) {
    okay = okay && quintic.point_extrema(0, 0, range);
  }
  track_allocations = false;
  check(okay && allocations == 0);
}

void check_critical_times()
{
  const double begin = .0037, end = .0193;
  const double width = end - begin;
  const auto expect = [&](
                        const std::array<double, 6> & coefficients,
                        const std::vector<double> & normalized, bool extra_candidates = false) {
    ci::PointCriticalTimes times;
    const ci::PointSegmentView view{begin, end, &coefficients, 1};
    check(ci::point_critical_times(view, 0, times));
    check(
      times.count >= normalized.size() && (extra_candidates || times.count == normalized.size()));
    check(times.seconds[0] == begin && times.seconds[times.count - 1] == end);
    for (std::size_t k = 0; k < times.count; ++k) {
      check(k == 0 || times.seconds[k] > times.seconds[k - 1]);
    }
    for (double u : normalized) {
      check(std::any_of(
        times.seconds.begin(), times.seconds.begin() + static_cast<std::ptrdiff_t>(times.count),
        [&](double t) { return std::abs(t - (begin + width * u)) < 1e-12; }));
    }
  };
  expect({1, 2, 0, 0, 0, 0}, {0, 1});
  expect({3, 0, 0, 0, 0, 0}, {0, 1});
  expect({0, 0, 3, -2, 0, 0}, {0, .5, 1});
  expect({0, 0, 0, 10, -15, 6}, {0, (3 - std::sqrt(3.)) / 6, .5, (3 + std::sqrt(3.)) / 6, 1});
  // All three derivatives share the repeated root of (u - 1/2)^4.
  expect({.0625, -.5, 1.5, -2, 1, 0}, {0, .5, 1});
  // Nine distinct internal roots across q', q'' and q''', plus both endpoints.
  expect(
    {0, .0384, -.2, .4666666666666667, -.5, .2},
    {0, .2, .5 - std::sqrt(.05), .5 - std::sqrt(1. / 60), .4, .5, .6, .5 + std::sqrt(1. / 60),
     .5 + std::sqrt(.05), .8, 1});
  for (double scale : {1e-250, 1e250}) {
    expect(
      {0, 0, 0, 10 * scale, -15 * scale, 6 * scale},
      {0, (3 - std::sqrt(3.)) / 6, .5, (3 + std::sqrt(3.)) / 6, 1}, true);
  }

  // Prepared segments expose each side of a node, including an acceleration jump.
  const double knot = .0103, finish = .0217;
  ci::PointTrajectoryBuilder builder(
    {1, {0, knot, finish}, {0, knot, knot}, {1, 1, 2}, {}}, .02, limits, 3);
  ci::PointSegmentView left{}, right{};
  check(builder.step(1) == 1 && builder.point_segment(0, left));
  ci::PointCriticalTimes left_times{}, right_times{};
  check(ci::point_critical_times(left, 0, left_times));
  check(left_times.seconds[left_times.count - 1] == knot);
  check(builder.step(1) == 1 && builder.point_segment(1, right));
  check(ci::point_critical_times(right, 0, right_times));
  check(right_times.seconds[0] == knot && right_times.seconds[right_times.count - 1] == finish);
  double q, v, a;
  check(ci::sample_point_segment(left, knot, {&q, &v, &a, 1}) == ci::SampleStatus::Ok);
  near(a, 0);
  check(ci::sample_point_segment(right, knot, {&q, &v, &a, 1}) == ci::SampleStatus::Ok);
  near(a, -8 / (finish - knot), 1e-9);

  std::array<std::array<double, 6>, 2> coefficients{{{1, 0, 0, 0, 0, 0}, {0, 0, 3, -2, 0, 0}}};
  ci::PointSegmentView view{begin, end, coefficients.data(), 2};
  ci::PointCriticalTimes times;
  check(ci::point_critical_times(view, 1, times) && times.count == 3);
  const auto rejects_view = [&](ci::PointSegmentView invalid, std::size_t joint = 0) {
    times.count = 7;
    check(!ci::point_critical_times(invalid, joint, times) && times.count == 0);
  };
  rejects_view(view, 2);
  rejects_view({begin, end, nullptr, 2});
  rejects_view({begin, end, coefficients.data(), 0});
  rejects_view({begin, begin, coefficients.data(), 2});
  rejects_view({end, begin, coefficients.data(), 2});
  rejects_view({std::numeric_limits<double>::quiet_NaN(), end, coefficients.data(), 2});
  rejects_view({begin, std::numeric_limits<double>::infinity(), coefficients.data(), 2});
  rejects_view(
    {-std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), coefficients.data(),
     2});
  for (double invalid :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    coefficients[1][5] = invalid;
    rejects_view(view, 1);
    check(ci::point_critical_times(view, 0, times));
  }
  coefficients[1] = {0, 0, 0, 10, -15, 6};
  allocations = 0;
  track_allocations = true;
  bool okay = true;
  for (unsigned k = 0; k < 100; ++k) {
    okay = okay && ci::point_critical_times(view, 1, times);
  }
  track_allocations = false;
  check(okay && allocations == 0);
}

void check_incremental_builder()
{
  // A fortyfold increase in duration cannot change the first preparation quantum.
  for (unsigned duration : {3U, 120U}) {
    ci::PointTrajectory input{14, {}, {}, {}, {}};
    const std::size_t point_count = duration * 100 + 1;
    input.times.reserve(point_count);
    input.positions.reserve(point_count * input.joints);
    input.velocities.reserve(point_count * input.joints);
    input.accelerations.reserve(point_count * input.joints);
    for (unsigned i = 0; i <= duration * 100; ++i) {
      const double time = static_cast<double>(i) / 100;
      const double u = time / duration;
      input.times.push_back(time);
      for (unsigned j = 1; j <= 14; ++j) {
        const double scale = .001 * j;
        input.positions.push_back(
          scale * (10 * std::pow(u, 3) - 15 * std::pow(u, 4) + 6 * std::pow(u, 5)));
        input.velocities.push_back(
          scale * (30 * u * u - 60 * std::pow(u, 3) + 30 * std::pow(u, 4)) / duration);
        input.accelerations.push_back(
          scale * (60 * u - 180 * u * u + 120 * std::pow(u, 3)) / (duration * duration));
      }
    }
    const ci::ResourceLimits larger{14, 12001, 0, 0};
    ci::PointTrajectoryBuilder builder(std::move(input), .01, larger, 5);
    const auto owned_bytes = builder.storage_bytes();
    check(owned_bytes <= ci::PointTrajectoryBuilder::estimated_storage_bytes(14, point_count, 5));
    check(builder.total_segments() == duration * 100 && builder.completed_segments() == 0);
    ci::PointSegmentView segment{};
    ci::PointExtrema extrema{};
    check(!builder.point_segment(0, segment) && !builder.point_extrema(0, 0, extrema));
    rejects([&] { builder.finish(); });
    check(builder.step(0) == 0 && builder.completed_segments() == 0);
    check(builder.step(3) == 3 && builder.completed_segments() == 3 && !builder.done());
    check(builder.point_segment(0, segment) && !builder.point_segment(3, segment));
    const auto * stable = segment.coefficients;
    check(builder.point_extrema(0, 13, extrema) && !builder.point_extrema(0, 14, extrema));
    allocations = 0;
    track_allocations = true;
    while (!builder.done()) {
      const auto before = builder.completed_segments();
      const auto produced = builder.step(7);
      check(produced > 0 && produced <= 7 && builder.completed_segments() == before + produced);
    }
    track_allocations = false;
    check(allocations == 0 && builder.step(1) == 0);
    check(builder.storage_bytes() == owned_bytes);
    auto curve = builder.finish();
    check(builder.storage_bytes() + curve.storage_bytes() == owned_bytes);
    check(curve.point_segments() == duration * 100 && !builder.done());
    check(curve.point_segment(0, segment) && segment.coefficients == stable);
    check(!builder.point_segment(0, segment));
    rejects([&] { builder.finish(); });
    rejects([&] { builder.step(1); });
    double q[14], v[14], a[14];
    // Independent known quintic and its analytic time derivatives, at non-knot times.
    for (unsigned i = 0; i <= 997; ++i) {
      const double u = static_cast<double>(i) / 997;
      const double t = duration * u;
      check(curve.sample(t, {q, v, a, 14}) == ci::SampleStatus::Ok);
      for (unsigned j = 0; j < 14; ++j) {
        const double scale = .001 * (j + 1);
        near(q[j], scale * (10 * std::pow(u, 3) - 15 * std::pow(u, 4) + 6 * std::pow(u, 5)), 1e-12);
        near(
          v[j], scale * (30 * u * u - 60 * std::pow(u, 3) + 30 * std::pow(u, 4)) / duration, 1e-10);
        near(
          a[j], scale * (60 * u - 180 * u * u + 120 * std::pow(u, 3)) / (duration * duration),
          1e-7);
      }
    }
  }
  for (unsigned degree : {1U, 3U, 5U}) {
    const auto input = degree == 1 ? linear_points() : degree == 3 ? cubic_points() : points();
    ci::PointTrajectoryBuilder builder(input, .1, limits, degree);
    check(
      builder.storage_bytes() <= ci::PointTrajectoryBuilder::estimated_storage_bytes(
                                   input.joints, input.times.size(), degree));
    builder.step(1);
    auto moved = std::move(builder);
    check(!builder.done() && builder.total_segments() == 0 && builder.storage_bytes() == 0);
    rejects([&] { builder.step(1); });
    moved.step(std::numeric_limits<std::size_t>::max());
    auto actual = moved.finish();
    auto expected = degree == 1   ? ci::PreparedTrajectory::linear(input, .1, limits)
                    : degree == 3 ? ci::PreparedTrajectory::cubic(input, .1, limits)
                                  : ci::PreparedTrajectory::quintic(input, .1, limits);
    for (std::size_t i = 0; i < actual.point_segments(); ++i) {
      ci::PointSegmentView a{}, b{};
      check(actual.point_segment(i, a) && expected.point_segment(i, b));
      for (std::size_t j = 0; j < a.joints; ++j) {
        check(a.coefficients[j] == b.coefficients[j]);
        ci::PointExtrema ea{}, eb{};
        check(actual.point_extrema(i, j, ea) && expected.point_extrema(i, j, eb));
        check(
          ea.position_min == eb.position_min && ea.position_max == eb.position_max &&
          ea.velocity_min == eb.velocity_min && ea.velocity_max == eb.velocity_max &&
          ea.acceleration_min == eb.acceleration_min && ea.acceleration_max == eb.acceleration_max);
      }
    }
  }
  // A late arithmetic overflow must not expose the successfully built prefix as a trajectory.
  ci::PointTrajectory input{
    1, {0, .01, .02}, {0, .001, std::numeric_limits<double>::max()}, {0, 0, 0}, {0, 0, 0}};
  ci::PointTrajectoryBuilder builder(input, .01, limits, 5);
  check(builder.step(1) == 1);
  rejects([&] { builder.step(1); });
  check(!builder.done());
  ci::PointSegmentView view{};
  check(!builder.point_segment(0, view));
  rejects([&] { builder.finish(); });
  rejects([&] { builder.step(1); });
  rejects([&] { ci::PointTrajectoryBuilder invalid(input, .01, limits, 2); });
  for (const auto & dimensions :
       {std::pair<std::size_t, std::size_t>{0, 2},
        {1, 1},
        {1, std::numeric_limits<std::size_t>::max()},
        {std::numeric_limits<std::size_t>::max(), 2}}) {
    rejects([&] {
      ci::PointTrajectoryBuilder::estimated_storage_bytes(dimensions.first, dimensions.second, 5);
    });
  }
  rejects([] { ci::PointTrajectoryBuilder::estimated_storage_bytes(1, 2, 2); });
  // Caller-owned spare capacity is visible, rather than silently undercharged.
  auto oversized = points();
  oversized.positions.reserve(1000);
  const auto logical_bytes = ci::PointTrajectoryBuilder::estimated_storage_bytes(
    oversized.joints, oversized.times.size(), 5);
  ci::PointTrajectoryBuilder spare(std::move(oversized), .01, limits, 5);
  check(spare.storage_bytes() > logical_bytes);
}

int main()
{
  try {
    const auto q = ci::PreparedTrajectory::quintic(points(), .01, limits);
    const auto cubic = ci::PreparedTrajectory::cubic(cubic_points(), .1, limits);
    const auto linear = ci::PreparedTrajectory::linear(linear_points(), .1, limits);
    check_point_inputs();
    check_incremental_builder();
    check_extrema();
    check_critical_times();
    check_cubic_boundaries();
    auto n = ci::PreparedTrajectory::timeopt(native(), limits);
    check(q.storage_bytes() >= (4 * sizeof(double) + 3 * 2 * 6 * sizeof(double)));
    const auto native_storage = n.storage_bytes();
    check(native_storage > 0);
    near(n.duration(), .5);
    double pos[2]{}, vel[2]{}, acc[2]{};
    ci::StateView view{pos, vel, acc, 2};
    near(cubic.duration(), .25);
    near(linear.duration(), .25);
    check(cubic.joints() == 2 && linear.joints() == 2);
    check(cubic.storage_bytes() >= (4 * sizeof(double) + 3 * 2 * 6 * sizeof(double)));
    check(linear.storage_bytes() == cubic.storage_bytes());
    for (int k = 0; k <= 100; ++k) {
      const double t = cubic.duration() * k / 100;
      check(cubic.sample(t, view) == ci::SampleStatus::Ok);
      for (int j = 0; j < 2; ++j) {
        near(pos[j], (j + 1) * (t * t * t - 2 * t * t + .5 * t + 1));
        near(vel[j], (j + 1) * (3 * t * t - 4 * t + .5));
        near(acc[j], (j + 1) * (6 * t - 4));
      }
    }
    const auto linear_input = linear_points();
    const double slopes[3][2]{{2, 4}, {-1, 4}, {3, 2}};
    for (std::size_t segment = 0; segment < 3; ++segment) {
      const double start = linear_input.times[segment];
      const double finish = linear_input.times[segment + 1];
      for (double t : {start, (start + finish) / 2, std::nextafter(finish, start)}) {
        check(linear.sample(t, view) == ci::SampleStatus::Ok);
        for (std::size_t j = 0; j < 2; ++j) {
          near(pos[j], linear_input.positions[2 * segment + j] + (t - start) * slopes[segment][j]);
          near(vel[j], slopes[segment][j]);
          near(acc[j], 0);
        }
      }
    }
    check(linear.sample(linear.duration(), view) == ci::SampleStatus::Ok);
    near(pos[0], 1.25);
    near(pos[1], -.1);
    near(vel[0], 3);
    near(vel[1], 2);
    for (int k = 0; k <= 100; ++k) {
      const double t = q.duration() * k / 100;
      check(q.sample(t, view) == ci::SampleStatus::Ok);
      for (int j = 0; j < 2; ++j) {
        near(pos[j], (j + 1) * (std::pow(t, 5) - 2 * std::pow(t, 3) + .5 * t * t));
        near(vel[j], (j + 1) * (5 * std::pow(t, 4) - 6 * t * t + t));
        near(acc[j], (j + 1) * (20 * std::pow(t, 3) - 12 * t + 1));
      }
    }
    // Check both sides of each point, including the shortened final interval.
    for (double t : {.01, .02}) {
      double lq[2], lv[2], la[2];
      check(q.sample(std::nextafter(t, 0.), {lq, lv, la, 2}) == ci::SampleStatus::Ok);
      check(q.sample(t, view) == ci::SampleStatus::Ok);
      for (int j = 0; j < 2; ++j) {
        near(pos[j], lq[j]);
        near(vel[j], lv[j]);
        near(acc[j], la[j]);
      }
    }
    view.joints = 1;
    for (int k = 100; k >= 0; --k) {
      const double t = n.duration() * k / 100;
      check(n.sample(t, view) == ci::SampleStatus::Ok);
      near(pos[0], 8 * t * t * t);
      near(vel[0], 24 * t * t);
      near(acc[0], 48 * t);
    }
    check(n.sample(-.001, view) == ci::SampleStatus::OutsideDomain);
    check(n.sample(n.duration() + .001, view) == ci::SampleStatus::OutsideDomain);
    check(
      n.sample(std::numeric_limits<double>::quiet_NaN(), view) == ci::SampleStatus::InvalidTime);
    check(n.sample(0, {nullptr, vel, acc, 1}) == ci::SampleStatus::InvalidOutput);
    check(n.sample(0, {pos, vel, acc, 2}) == ci::SampleStatus::InvalidOutput);
    ci::PreparedTrajectory empty;
    check(empty.storage_bytes() == 0);
    check(empty.sample(0, view) == ci::SampleStatus::NotPrepared);
    auto moved = std::move(n);
    check(n.storage_bytes() == 0 && moved.storage_bytes() == native_storage);
    check(n.sample(0, view) == ci::SampleStatus::NotPrepared);
    check(moved.sample(0, view) == ci::SampleStatus::Ok);
    rejects([&] {
      auto x = points();
      x.times[1] = 0;
      ci::PreparedTrajectory::quintic(x, .01, limits);
    });
    rejects([&] {
      auto x = points();
      x.accelerations.pop_back();
      ci::PreparedTrajectory::quintic(x, .01, limits);
    });
    rejects([&] {
      auto x = points();
      x.positions[0] = INFINITY;
      ci::PreparedTrajectory::quintic(x, .01, limits);
    });
    rejects([&] { ci::PreparedTrajectory::quintic(points(), .009, limits); });
    rejects([&] {
      auto small = limits;
      small.max_points = 2;
      ci::PreparedTrajectory::quintic(points(), .01, small);
    });
    rejects([&] {
      auto x = native();
      x.squared_speed.coefficients = {1, -2, -2, 1};
      ci::PreparedTrajectory::timeopt(x, limits);
    });
    rejects([&] {
      auto x = native();
      x.squared_speed.coefficients[0] = 0;
      ci::PreparedTrajectory::timeopt(x, limits);
    });
    rejects([&] {
      auto x = native();
      x.progress_grid[2] = NAN;
      ci::PreparedTrajectory::timeopt(x, limits);
    });
    rejects([&] {
      auto x = native();
      x.path.knots.pop_back();
      ci::PreparedTrajectory::timeopt(x, limits);
    });
    rejects([&] {
      auto small = limits;
      small.max_spline_coefficients = 3;
      ci::PreparedTrajectory::timeopt(native(), small);
    });
    // Negative control coefficients do not imply a negative spline: its interior
    // extrema, rather than coefficient signs, determine admission here.
    auto positive = native();
    positive.squared_speed.coefficients = {1, -.2, -.2, 1};
    positive.progress_grid.clear();
    for (int i = 0; i <= 100; ++i) {
      positive.progress_grid.push_back(i / 100.);
    }
    auto variable = ci::PreparedTrajectory::timeopt(positive, limits);
    check(variable.sample(variable.duration() * .37, view) == ci::SampleStatus::Ok);
    // The API must work for caller-provided joint counts, not only the benchmark robot.
    auto many = native();
    many.path.dimensions = 17;
    many.path.coefficients.clear();
    for (double value : {0., 0., 0., 1.}) {
      for (int j = 0; j < 17; ++j) {
        many.path.coefficients.push_back(value);
      }
    }
    auto many_prepared = ci::PreparedTrajectory::timeopt(many, limits);
    std::vector<double> mq(17), mv(17), ma(17);
    check(many_prepared.sample(.25, {mq.data(), mv.data(), ma.data(), 17}) == ci::SampleStatus::Ok);
    near(mq.back(), .125);
    // Actual sample calls, including status errors, must allocate no memory.
    allocations = 0;
    track_allocations = true;
    bool success = true;
    for (int i = 0; i < 10000; ++i) {
      success = success && moved.storage_bytes() == native_storage;
      success = success && moved.sample((i % 501) * .001, view) == ci::SampleStatus::Ok;
      success = success && q.sample((i % 26) * .001, {pos, vel, acc, 2}) == ci::SampleStatus::Ok;
      success =
        success && cubic.sample((i % 251) * .001, {pos, vel, acc, 2}) == ci::SampleStatus::Ok;
      success =
        success && linear.sample((i % 251) * .001, {pos, vel, acc, 2}) == ci::SampleStatus::Ok;
      success = success && moved.sample(-1, view) == ci::SampleStatus::OutsideDomain;
    }
    track_allocations = false;
    check(success && allocations == 0);
    std::atomic<bool> concurrent_ok{true};
    auto sample_shared = [&] {
      double a, b, c;
      double pq[2], pv[2], pa[2];
      for (int i = 0; i < 1000; ++i) {
        const double t = (i % 499) * .001;
        if (
          moved.sample(t, {&a, &b, &c, 1}) != ci::SampleStatus::Ok ||
          std::abs(a - 8 * t * t * t) > 1e-10) {
          concurrent_ok = false;
        }
        const double point_time = (i % 251) * .001;
        if (
          cubic.sample(point_time, {pq, pv, pa, 2}) != ci::SampleStatus::Ok ||
          std::abs(
            pq[1] - 2 * (point_time * point_time * point_time - 2 * point_time * point_time +
                         .5 * point_time + 1)) > 1e-10 ||
          linear.sample(point_time, {pq, pv, pa, 2}) != ci::SampleStatus::Ok || pa[0] != 0) {
          concurrent_ok = false;
        }
      }
    };
    std::thread first(sample_shared), second(sample_shared);
    first.join();
    second.join();
    check(concurrent_ok);
    std::cout << "PASS: analytic curves, continuity, domain, validation, variable axes, move "
                 "lifetime, allocation-free and concurrent sampling\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
