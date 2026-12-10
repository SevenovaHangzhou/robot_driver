#include "ctrl_trajectory_interpolation/trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ctrl_trajectory_interpolation
{
namespace
{
void require(bool condition, const char * message)
{
  if (!condition) {
    throw std::invalid_argument(message);
  }
}
bool finite(const std::vector<double> & values)
{
  return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
}
void increasing(const std::vector<double> & values)
{
  require(values.size() >= 2 && finite(values), "Grid must have at least two finite values");
  for (std::size_t i = 1; i < values.size(); ++i) {
    require(values[i] > values[i - 1], "Grid must be strictly increasing");
  }
}
std::size_t cell(const std::vector<double> & grid, double value) noexcept
{
  const auto next = std::upper_bound(grid.begin(), grid.end(), value);
  return std::min(static_cast<std::size_t>(next - grid.begin() - 1), grid.size() - 2);
}
struct Scalar
{
  double q, v, a;
};
using Coefficients = std::array<long double, 6>;
struct Roots
{
  // Including a near-zero stationary point is conservative for range evaluation.
  // Degree is at most four; the derivative partition tree has at most 29 entries,
  // even when roundoff retains additional near-zero stationary candidates.
  std::array<long double, 32> values{};
  std::size_t count{};
};
long double polynomial(const Coefficients & c, unsigned degree, long double u) noexcept
{
  long double value = c[degree];
  while (degree > 0) {
    value = value * u + c[--degree];
  }
  return value;
}
Roots unit_roots(Coefficients c, unsigned degree) noexcept
{
  while (degree > 0 && c[degree] == 0) {
    --degree;
  }
  Roots result;
  if (degree == 0) {
    return result;
  }
  if (degree == 1) {
    const long double root = -c[0] / c[1];
    if (root >= 0 && root <= 1) {
      result.values[result.count++] = root;
    }
    return result;
  }
  Coefficients derivative{};
  long double scale = 0;
  for (unsigned k = 0; k <= degree; ++k) {
    scale += std::abs(c[k]);
    if (k > 0) {
      derivative[k - 1] = k * c[k];
    }
  }
  const auto stationary = unit_roots(derivative, degree - 1);
  const long double error = 64 * std::numeric_limits<long double>::epsilon() * scale;
  long double left = 0, left_value = c[0];
  if (std::abs(left_value) <= error) {
    result.values[result.count++] = 0;
  }
  for (std::size_t i = 0; i <= stationary.count; ++i) {
    const long double right = i < stationary.count ? stationary.values[i] : 1;
    const long double right_value = polynomial(c, degree, right);
    if (
      left < right &&
      ((left_value < 0 && right_value > 0) || (left_value > 0 && right_value < 0))) {
      long double low = left, high = right, low_value = left_value;
      for (unsigned iteration = 0; iteration < 80; ++iteration) {
        const long double middle = (low + high) / 2;
        const long double value = polynomial(c, degree, middle);
        if (value == 0) {
          low = high = middle;
          break;
        }
        if ((low_value < 0) == (value < 0)) {
          low = middle;
          low_value = value;
        } else {
          high = middle;
        }
      }
      result.values[result.count++] = (low + high) / 2;
    }
    if (
      std::abs(right_value) <= error &&
      (result.count == 0 || result.values[result.count - 1] != right)) {
      result.values[result.count++] = right;
    }
    left = right;
    left_value = right_value;
  }
  return result;
}
std::pair<double, double> polynomial_range(const Coefficients & c, unsigned degree) noexcept
{
  Coefficients derivative{};
  for (unsigned k = 1; k <= degree; ++k) {
    derivative[k - 1] = k * c[k];
  }
  const auto roots = unit_roots(derivative, degree - 1);
  long double lower = std::min(c[0], polynomial(c, degree, 1));
  long double upper = std::max(c[0], polynomial(c, degree, 1));
  for (std::size_t k = 0; k < roots.count; ++k) {
    const auto value = polynomial(c, degree, roots.values[k]);
    lower = std::min(lower, value);
    upper = std::max(upper, value);
  }
  return {static_cast<double>(lower), static_cast<double>(upper)};
}
struct Polynomial
{
  std::size_t dimensions{};
  std::vector<double> breaks;
  std::vector<std::array<double, 4>> coefficients;
  Scalar at(std::size_t segment, double s, std::size_t axis) const noexcept
  {
    const double h = breaks[segment + 1] - breaks[segment];
    const double u = (s - breaks[segment]) / h;
    const auto & c = coefficients[segment * dimensions + axis];
    return {
      ((c[3] * u + c[2]) * u + c[1]) * u + c[0], ((3 * c[3] * u + 2 * c[2]) * u + c[1]) / h,
      (6 * c[3] * u + 2 * c[2]) / (h * h)};
  }
  double value(double s) const noexcept { return at(cell(breaks, s), s, 0).q; }
};
struct SplineDerivative
{
  std::size_t degree, dimensions;
  std::vector<double> knots, coefficients;
  double value(double s, std::size_t axis) const
  {
    const std::size_t count = coefficients.size() / dimensions;
    const auto span = std::clamp(cell(knots, s), degree, count - 1);
    std::array<double, 4> d{};
    for (std::size_t j = 0; j <= degree; ++j) {
      d[j] = coefficients[(span - degree + j) * dimensions + axis];
    }
    for (std::size_t r = 1; r <= degree; ++r) {
      for (std::size_t j = degree + 1; j-- > r;) {
        const double width = knots[span + 1 + j - r] - knots[span - degree + j];
        const double alpha = width == 0 ? 0 : (s - knots[span - degree + j]) / width;
        d[j] = (1 - alpha) * d[j - 1] + alpha * d[j];
      }
    }
    return d[degree];
  }
  SplineDerivative derivative() const
  {
    SplineDerivative out{degree - 1, dimensions, {knots.begin() + 1, knots.end() - 1}, {}};
    const auto count = coefficients.size() / dimensions;
    out.coefficients.resize((count - 1) * dimensions);
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const double h = knots[i + degree + 1] - knots[i + 1];
      for (std::size_t j = 0; j < dimensions; ++j) {
        out.coefficients[i * dimensions + j] =
          h == 0
            ? 0
            : static_cast<double>(degree) *
                (coefficients[(i + 1) * dimensions + j] - coefficients[i * dimensions + j]) / h;
      }
    }
    require(finite(out.coefficients), "Spline derivative overflow");
    return out;
  }
};
Polynomial convert(const CubicBSpline & in, const ResourceLimits & limits)
{
  require(in.dimensions > 0 && in.dimensions <= limits.max_joints, "Invalid spline dimensions");
  require(in.coefficients.size() % in.dimensions == 0, "Incomplete spline coefficients");
  const auto count = in.coefficients.size() / in.dimensions;
  require(
    count >= 4 && count <= limits.max_spline_coefficients, "Spline coefficient budget exceeded");
  require(in.knots.size() >= 4 && in.knots.size() - 4 == count, "Invalid cubic knot count");
  require(finite(in.knots) && finite(in.coefficients), "Nonfinite spline input");
  require(std::is_sorted(in.knots.begin(), in.knots.end()), "Unsorted spline knots");
  require(in.knots[3] <= 0 && in.knots[count] >= 1, "Spline domain must cover [0,1]");
  // This module promises C2 geometry/timing. Multiple interior knots reduce continuity.
  for (std::size_t i = 1; i < in.knots.size(); ++i) {
    require(
      !(in.knots[i] > 0 && in.knots[i] < 1 && in.knots[i] == in.knots[i - 1]),
      "Repeated interior knot is not C2");
  }
  Polynomial out{in.dimensions, {0}, {}};
  for (double k : in.knots) {
    if (k > 0 && k < 1) {
      out.breaks.push_back(k);
    }
  }
  out.breaks.push_back(1);
  SplineDerivative d0{3, in.dimensions, in.knots, in.coefficients};
  const auto d1 = d0.derivative(), d2 = d1.derivative(), d3 = d2.derivative();
  for (std::size_t i = 0; i + 1 < out.breaks.size(); ++i) {
    const double s = out.breaks[i], h = out.breaks[i + 1] - s;
    for (std::size_t j = 0; j < in.dimensions; ++j) {
      std::array<double, 4> c{
        d0.value(s, j), d1.value(s, j) * h, d2.value(s, j) * h * h / 2,
        d3.value(s, j) * h * h * h / 6};
      for (double v : c) {
        require(std::isfinite(v), "Polynomial conversion overflow");
      }
      out.coefficients.push_back(c);
    }
  }
  return out;
}
void positive_speed(const Polynomial & p)
{
  for (const auto & c : p.coefficients) {
    const auto check = [&](double u) {
      const double x = ((c[3] * u + c[2]) * u + c[1]) * u + c[0];
      require(std::isfinite(x) && x > 0, "Squared path speed must be strictly positive throughout");
    };
    check(0);
    check(1);
    const double a = 3 * c[3], b = 2 * c[2], d = c[1];
    const auto root = [&](double u) {
      if (u > 0 && u < 1) {
        check(u);
      }
    };
    if (a == 0) {
      if (b != 0) {
        root(-d / b);
      }
      continue;
    }
    // Scale before discriminant evaluation to avoid overflow.
    const double scale = std::max({std::abs(a), std::abs(b), std::abs(d)});
    const double aa = a / scale, bb = b / scale, dd = d / scale;
    const double disc = bb * bb - 4 * aa * dd;
    if (disc >= 0) {
      const double q = -.5 * (bb + std::copysign(std::sqrt(disc), bb));
      root(q / aa);
      if (q != 0) {
        root(dd / q);
      }
    }
  }
}
// Gauss-Legendre nodes/weights on [0,1]; numerical method, not motion policy.
constexpr std::array<double, 16> nodes{
  0.0052995325041750307, 0.0277124884633837,  0.067184398806084122, 0.1222977958224985,
  0.19106187779867811,   0.27099161117138632, 0.35919822461037054,  0.45249374508118129,
  0.54750625491881877,   0.64080177538962946, 0.72900838882861363,  0.80893812220132189,
  0.87770220417750155,   0.93281560119391593, 0.9722875115366163,   0.99470046749582497};
constexpr std::array<double, 16> weights{
  0.013576229705877019, 0.031126761969323853, 0.047579255841246296, 0.062314485627767015,
  0.074797994408288382, 0.08457825969750131,  0.091301707522461806, 0.094725305227534293,
  0.094725305227534293, 0.091301707522461806, 0.08457825969750131,  0.074797994408288382,
  0.062314485627767015, 0.047579255841246296, 0.031126761969323853, 0.013576229705877019};
double integrate(const Polynomial & x, double left, double right) noexcept
{
  double sum = 0;
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    sum += weights[k] / std::sqrt(x.value(left + (right - left) * nodes[k]));
  }
  return (right - left) * sum;
}
}  // namespace

struct PreparedTrajectory::Impl
{
  Impl() = default;
  std::size_t axes{};
  bool native{};
  double tolerance{};
  std::vector<double> times, progress;
  std::vector<std::array<double, 6>> point_polynomials;
  Polynomial path, speed;
};
PreparedTrajectory::PreparedTrajectory() noexcept = default;
PreparedTrajectory::~PreparedTrajectory() = default;
PreparedTrajectory::PreparedTrajectory(PreparedTrajectory &&) noexcept = default;
PreparedTrajectory & PreparedTrajectory::operator=(PreparedTrajectory &&) noexcept = default;
PreparedTrajectory::PreparedTrajectory(std::unique_ptr<const Impl> p) noexcept : impl_(std::move(p))
{
}
std::size_t PreparedTrajectory::joints() const noexcept
{
  return impl_ ? impl_->axes : 0;
}
double PreparedTrajectory::duration() const noexcept
{
  return impl_ ? impl_->times.back() : 0;
}
std::size_t PreparedTrajectory::storage_bytes() const noexcept
{
  if (!impl_) {
    return 0;
  }
  const auto & p = *impl_;
  return sizeof(Impl) +
         sizeof(double) * (p.times.capacity() + p.progress.capacity() + p.path.breaks.capacity() +
                           p.speed.breaks.capacity()) +
         sizeof(std::array<double, 6>) * p.point_polynomials.capacity() +
         sizeof(std::array<double, 4>) *
           (p.path.coefficients.capacity() + p.speed.coefficients.capacity());
}

std::size_t PreparedTrajectory::point_segments() const noexcept
{
  return impl_ && !impl_->native ? impl_->times.size() - 1 : 0;
}
bool PreparedTrajectory::point_segment(
  std::size_t segment, PointSegmentView & output) const noexcept
{
  if (segment >= point_segments()) {
    return false;
  }
  const auto & p = *impl_;
  output = {
    p.times[segment], p.times[segment + 1], p.point_polynomials.data() + segment * p.axes, p.axes};
  return true;
}
SampleStatus sample_point_segment(
  const PointSegmentView & segment, double seconds, StateView output) noexcept
{
  if (!std::isfinite(seconds)) {
    return SampleStatus::InvalidTime;
  }
  if (
    !segment.coefficients || segment.joints == 0 || !std::isfinite(segment.begin_seconds) ||
    !std::isfinite(segment.end_seconds) || segment.end_seconds <= segment.begin_seconds) {
    return SampleStatus::NotPrepared;
  }
  if (seconds < segment.begin_seconds || seconds > segment.end_seconds) {
    return SampleStatus::OutsideDomain;
  }
  if (
    output.joints != segment.joints || !output.positions || !output.velocities ||
    !output.accelerations) {
    return SampleStatus::InvalidOutput;
  }
  const double h = segment.end_seconds - segment.begin_seconds;
  const double u = (seconds - segment.begin_seconds) / h;
  for (std::size_t j = 0; j < segment.joints; ++j) {
    const auto & c = segment.coefficients[j];
    const Scalar state{
      ((((c[5] * u + c[4]) * u + c[3]) * u + c[2]) * u + c[1]) * u + c[0],
      ((((5 * c[5] * u + 4 * c[4]) * u + 3 * c[3]) * u + 2 * c[2]) * u + c[1]) / h,
      (((20 * c[5] * u + 12 * c[4]) * u + 6 * c[3]) * u + 2 * c[2]) / (h * h)};
    if (!std::isfinite(state.q) || !std::isfinite(state.v) || !std::isfinite(state.a)) {
      return SampleStatus::NumericalFailure;
    }
    output.positions[j] = state.q;
    output.velocities[j] = state.v;
    output.accelerations[j] = state.a;
  }
  return SampleStatus::Ok;
}
bool point_critical_times(
  const PointSegmentView & view, std::size_t joint, PointCriticalTimes & output) noexcept
{
  output.count = 0;
  if (
    !view.coefficients || joint >= view.joints || !std::isfinite(view.begin_seconds) ||
    !std::isfinite(view.end_seconds) || view.end_seconds <= view.begin_seconds ||
    !std::isfinite(view.end_seconds - view.begin_seconds)) {
    return false;
  }
  Coefficients c{};
  for (std::size_t k = 0; k < c.size(); ++k) {
    if (!std::isfinite(view.coefficients[joint][k])) {
      return false;
    }
    c[k] = view.coefficients[joint][k];
  }
  PointCriticalTimes result;
  result.seconds[result.count++] = view.begin_seconds;
  result.seconds[result.count++] = view.end_seconds;
  const long double begin = view.begin_seconds;
  const long double width = static_cast<long double>(view.end_seconds) - begin;
  for (unsigned order = 1; order <= 3; ++order) {
    // Positive time scaling changes derivative magnitudes, not their roots.
    for (unsigned k = 0; k <= 5 - order; ++k) {
      c[k] = (k + 1) * c[k + 1];
      if (!std::isfinite(c[k])) {
        return false;
      }
    }
    c[6 - order] = 0;
    const auto roots = unit_roots(c, 5 - order);
    for (std::size_t k = 0; k < roots.count; ++k) {
      const auto u = roots.values[k];
      if (!(u > 0 && u < 1)) {
        continue;
      }
      const double time = static_cast<double>(std::fma(width, u, begin));
      if (
        !std::isfinite(time) || time < view.begin_seconds || time > view.end_seconds ||
        result.count == result.seconds.size()) {
        return false;
      }
      result.seconds[result.count++] = time;
    }
  }
  const auto last = result.seconds.begin() + static_cast<std::ptrdiff_t>(result.count);
  std::sort(result.seconds.begin(), last);
  result.count =
    static_cast<std::size_t>(std::unique(result.seconds.begin(), last) - result.seconds.begin());
  output = result;
  return true;
}
namespace
{
bool segment_extrema(
  const PointSegmentView & view, std::size_t joint, PointExtrema & output) noexcept
{
  const long double h = view.end_seconds - view.begin_seconds;
  Coefficients c{};
  std::copy(view.coefficients[joint].begin(), view.coefficients[joint].end(), c.begin());
  std::array<std::pair<double, double>, 3> ranges;
  for (unsigned order = 0; order < 3; ++order) {
    ranges[order] = polynomial_range(c, 5 - order);
    if (!std::isfinite(ranges[order].first) || !std::isfinite(ranges[order].second)) {
      return false;
    }
    for (unsigned k = 0; k < 5 - order; ++k) {
      c[k] = (k + 1) * c[k + 1] / h;
    }
    c[5 - order] = 0;
  }
  output = {ranges[0].first,  ranges[0].second, ranges[1].first,
            ranges[1].second, ranges[2].first,  ranges[2].second};
  return true;
}
}  // namespace
bool PreparedTrajectory::point_extrema(
  std::size_t segment, std::size_t joint, PointExtrema & output) const noexcept
{
  PointSegmentView view{};
  return joint < joints() && point_segment(segment, view) && segment_extrema(view, joint, output);
}

struct PointTrajectoryBuilder::Impl
{
  PointTrajectory input;
  std::unique_ptr<PreparedTrajectory::Impl> output;
  unsigned degree;
  std::size_t completed{};
  bool failed{};
  Impl(
    PointTrajectory in, double max_interval_seconds, const ResourceLimits & limits,
    unsigned requested_degree)
  : input(std::move(in)),
    output(std::make_unique<PreparedTrajectory::Impl>()),
    degree(requested_degree)
  {
    require(degree == 1 || degree == 3 || degree == 5, "Unsupported point polynomial degree");
    const auto & source = input;
    require(source.joints > 0 && source.joints <= limits.max_joints, "Joint budget exceeded");
    require(source.times.size() <= limits.max_points, "Point budget exceeded");
    increasing(source.times);
    require(source.times.front() == 0, "First point time must be zero");
    require(
      std::isfinite(max_interval_seconds) && max_interval_seconds > 0,
      "Invalid maximum point interval");
    const auto complete = [&](const std::vector<double> & values) {
      return values.size() / source.joints == source.times.size() &&
             values.size() % source.joints == 0 && finite(values);
    };
    require(complete(source.positions), "Invalid position shape or nonfinite input");
    require(
      degree >= 3 ? complete(source.velocities) : source.velocities.empty(),
      "Velocity input must be complete for cubic/quintic and empty for linear");
    require(
      degree == 5 ? complete(source.accelerations) : source.accelerations.empty(),
      "Acceleration input must be complete for quintic and empty for linear/cubic");

    for (std::size_t i = 0; i + 1 < source.times.size(); ++i) {
      const double h = source.times[i + 1] - source.times[i];
      const double roundoff =
        8 * std::numeric_limits<double>::epsilon() * std::max(1., source.times[i + 1]);
      require(h <= max_interval_seconds + roundoff, "Point interval exceeds configured profile");
    }
    output->axes = source.joints;
    output->times = source.times;
    output->point_polynomials.reserve((source.times.size() - 1) * source.joints);
  }
  void build_segment()
  {
    const auto & in = input;
    const auto i = completed;
    const double h = in.times[i + 1] - in.times[i];
    for (std::size_t j = 0; j < in.joints; ++j) {
      const auto k = i * in.joints + j, l = k + in.joints;
      const double delta = in.positions[l] - in.positions[k];
      std::array<double, 6> c{in.positions[k], delta, 0, 0, 0, 0};
      if (degree >= 3) {
        const double v0 = in.velocities[k] * h, v1 = in.velocities[l] * h;
        c[1] = v0;
        if (degree == 3) {
          c[2] = 3 * delta - 2 * v0 - v1;
          c[3] = -2 * delta + v0 + v1;
        } else {
          const double a0 = in.accelerations[k] * h * h, a1 = in.accelerations[l] * h * h;
          c[2] = a0 / 2;
          c[3] = (20 * delta - 12 * v0 - 8 * v1 - 3 * a0 + a1) / 2;
          c[4] = (-30 * delta + 16 * v0 + 14 * v1 + 3 * a0 - 2 * a1) / 2;
          c[5] = (12 * delta - 6 * v0 - 6 * v1 - a0 + a1) / 2;
        }
      }
      for (double v : c) {
        require(std::isfinite(v), "Point polynomial coefficient overflow");
      }
      output->point_polynomials.push_back(c);
    }
    ++completed;
  }
};
PointTrajectoryBuilder::PointTrajectoryBuilder(
  PointTrajectory input, double max_interval_seconds, const ResourceLimits & limits,
  unsigned degree)
: impl_(std::make_unique<Impl>(std::move(input), max_interval_seconds, limits, degree))
{
}
PointTrajectoryBuilder::~PointTrajectoryBuilder() = default;
PointTrajectoryBuilder::PointTrajectoryBuilder(PointTrajectoryBuilder &&) noexcept = default;
PointTrajectoryBuilder & PointTrajectoryBuilder::operator=(PointTrajectoryBuilder &&) noexcept =
  default;
std::size_t PointTrajectoryBuilder::estimated_storage_bytes(
  std::size_t joints, std::size_t points, unsigned degree)
{
  require(joints > 0 && points >= 2, "Invalid point storage dimensions");
  require(degree == 1 || degree == 3 || degree == 5, "Unsupported point polynomial degree");
  const auto add = [](std::size_t a, std::size_t b) {
    require(b <= std::numeric_limits<std::size_t>::max() - a, "Point storage size overflow");
    return a + b;
  };
  const auto multiply = [](std::size_t a, std::size_t b) {
    require(
      a == 0 || b <= std::numeric_limits<std::size_t>::max() / a, "Point storage size overflow");
    return a * b;
  };
  const std::size_t fields = degree == 5 ? 3 : degree == 3 ? 2 : 1;
  auto bytes = add(sizeof(Impl), sizeof(PreparedTrajectory::Impl));
  bytes = add(bytes, multiply(points, 2 * sizeof(double)));
  bytes = add(bytes, multiply(multiply(points, joints), fields * sizeof(double)));
  return add(bytes, multiply(multiply(points - 1, joints), sizeof(std::array<double, 6>)));
}
std::size_t PointTrajectoryBuilder::storage_bytes() const noexcept
{
  if (!impl_) {
    return 0;
  }
  const auto & input = impl_->input;
  auto bytes =
    sizeof(Impl) + sizeof(double) * (input.times.capacity() + input.positions.capacity() +
                                     input.velocities.capacity() + input.accelerations.capacity());
  if (impl_->output) {
    bytes += sizeof(PreparedTrajectory::Impl) + sizeof(double) * impl_->output->times.capacity() +
             sizeof(std::array<double, 6>) * impl_->output->point_polynomials.capacity();
  }
  return bytes;
}
std::size_t PointTrajectoryBuilder::step(std::size_t max_segments)
{
  require(impl_ && impl_->output && !impl_->failed, "Point builder is failed or consumed");
  const auto count = std::min(max_segments, total_segments() - impl_->completed);
  try {
    for (std::size_t i = 0; i < count; ++i) {
      impl_->build_segment();
    }
  } catch (...) {
    impl_->failed = true;
    throw;
  }
  return count;
}
std::size_t PointTrajectoryBuilder::completed_segments() const noexcept
{
  return impl_ && impl_->output && !impl_->failed ? impl_->completed : 0;
}
std::size_t PointTrajectoryBuilder::total_segments() const noexcept
{
  return impl_ ? impl_->input.times.size() - 1 : 0;
}
bool PointTrajectoryBuilder::done() const noexcept
{
  return impl_ && impl_->output && !impl_->failed && impl_->completed == total_segments();
}
bool PointTrajectoryBuilder::point_segment(
  std::size_t segment, PointSegmentView & output) const noexcept
{
  if (segment >= completed_segments()) {
    return false;
  }
  const auto & p = *impl_->output;
  output = {
    p.times[segment], p.times[segment + 1], p.point_polynomials.data() + segment * p.axes, p.axes};
  return true;
}
bool PointTrajectoryBuilder::point_extrema(
  std::size_t segment, std::size_t joint, PointExtrema & output) const noexcept
{
  PointSegmentView view{};
  return point_segment(segment, view) && joint < view.joints &&
         segment_extrema(view, joint, output);
}
PreparedTrajectory PointTrajectoryBuilder::finish()
{
  require(done(), "Point builder must complete before finish");
  return PreparedTrajectory(std::move(impl_->output));
}

PreparedTrajectory PreparedTrajectory::linear(
  const PointTrajectory & in, double max_interval_seconds, const ResourceLimits & limits)
{
  PointTrajectoryBuilder builder(in, max_interval_seconds, limits, 1);
  builder.step(builder.total_segments());
  return builder.finish();
}
PreparedTrajectory PreparedTrajectory::cubic(
  const PointTrajectory & in, double max_interval_seconds, const ResourceLimits & limits)
{
  PointTrajectoryBuilder builder(in, max_interval_seconds, limits, 3);
  builder.step(builder.total_segments());
  return builder.finish();
}
PreparedTrajectory PreparedTrajectory::quintic(
  const PointTrajectory & in, double max_interval_seconds, const ResourceLimits & limits)
{
  PointTrajectoryBuilder builder(in, max_interval_seconds, limits, 5);
  builder.step(builder.total_segments());
  return builder.finish();
}

PreparedTrajectory PreparedTrajectory::timeopt(
  const TimeOptTrajectory & in, const ResourceLimits & limits)
{
  require(in.squared_speed.dimensions == 1, "Squared path speed must be scalar");
  require(
    std::isfinite(in.time_tolerance_seconds) && in.time_tolerance_seconds > 0,
    "Invalid numerical tolerance");
  require(in.progress_grid.size() <= limits.max_time_grid_points, "Time grid budget exceeded");
  increasing(in.progress_grid);
  require(
    in.progress_grid.front() == 0 && in.progress_grid.back() == 1, "Progress grid must span [0,1]");
  auto out = std::make_unique<Impl>();
  out->native = true;
  out->axes = in.path.dimensions;
  out->tolerance = in.time_tolerance_seconds;
  out->path = convert(in.path, limits);
  out->speed = convert(in.squared_speed, limits);
  positive_speed(out->speed);
  out->progress = in.progress_grid;
  out->progress.insert(out->progress.end(), out->speed.breaks.begin(), out->speed.breaks.end());
  std::sort(out->progress.begin(), out->progress.end());
  out->progress.erase(std::unique(out->progress.begin(), out->progress.end()), out->progress.end());
  require(out->progress.size() <= limits.max_time_grid_points, "Merged time grid budget exceeded");
  out->times.push_back(0);
  for (std::size_t i = 0; i + 1 < out->progress.size(); ++i) {
    const double l = out->progress[i], r = out->progress[i + 1], mid = (l + r) / 2;
    const double dt = integrate(out->speed, l, r);
    const double refined = integrate(out->speed, l, mid) + integrate(out->speed, mid, r);
    require(
      std::isfinite(dt) && dt > 0 && std::abs(dt - refined) <= out->tolerance * (r - l),
      "Time integration needs a finer progress grid");
    out->times.push_back(out->times.back() + dt);
  }
  increasing(out->times);
  return PreparedTrajectory(std::move(out));
}

SampleStatus PreparedTrajectory::sample(double seconds, StateView output) const noexcept
{
  if (!impl_) {
    return SampleStatus::NotPrepared;
  }
  if (!std::isfinite(seconds)) {
    return SampleStatus::InvalidTime;
  }
  if (seconds < 0 || seconds > duration()) {
    return SampleStatus::OutsideDomain;
  }
  if (
    output.joints != joints() || !output.positions || !output.velocities || !output.accelerations) {
    return SampleStatus::InvalidOutput;
  }
  const auto & p = *impl_;
  const auto i = cell(p.times, seconds);
  if (!p.native) {
    return sample_point_segment(
      {p.times[i], p.times[i + 1], p.point_polynomials.data() + i * p.axes, p.axes}, seconds,
      output);
  }
  double s = 0, speed = 0, x = 0, dx = 0;
  std::size_t segment = 0;
  if (p.native) {
    const double l = p.progress[i], r = p.progress[i + 1];
    s = l + (r - l) * (seconds - p.times[i]) / (p.times[i + 1] - p.times[i]);
    for (int iteration = 0; iteration < 8; ++iteration) {
      s = std::clamp(
        s - (p.times[i] + integrate(p.speed, l, s) - seconds) * std::sqrt(p.speed.value(s)), l, r);
    }
    if (seconds == 0) {
      s = 0;
    }
    if (seconds == duration()) {
      s = 1;
    }
    const double residual = p.times[i] + integrate(p.speed, l, s) - seconds;
    if (!std::isfinite(s) || !std::isfinite(residual) || std::abs(residual) > p.tolerance) {
      return SampleStatus::NumericalFailure;
    }
    const auto state = p.speed.at(cell(p.speed.breaks, s), s, 0);
    x = state.q;
    dx = state.v;
    speed = std::sqrt(x);
    segment = cell(p.path.breaks, s);
  }
  for (std::size_t j = 0; j < p.axes; ++j) {
    const auto geometry = p.path.at(segment, s, j);
    const Scalar state{geometry.q, geometry.v * speed, geometry.a * x + .5 * geometry.v * dx};
    if (!std::isfinite(state.q) || !std::isfinite(state.v) || !std::isfinite(state.a)) {
      return SampleStatus::NumericalFailure;
    }
    output.positions[j] = state.q;
    output.velocities[j] = state.v;
    output.accelerations[j] = state.a;
  }
  return SampleStatus::Ok;
}
}  // namespace ctrl_trajectory_interpolation
