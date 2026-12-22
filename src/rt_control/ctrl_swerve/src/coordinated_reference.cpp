#include "ctrl_swerve/coordinated_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kRoundoff = 128.0 * std::numeric_limits<double>::epsilon();
constexpr unsigned int kBoundPieces = 256U;

// Outward-rounded elementary operations; exact zero identities retain stationary curves.
struct Interval
{
  double lo;
  double hi;
};

double down(double x) noexcept
{
  return std::nextafter(x, -kInfinity);
}
double up(double x) noexcept
{
  return std::nextafter(x, kInfinity);
}
Interval point(double x) noexcept
{
  return {x, x};
}
bool zero(Interval x) noexcept
{
  return x.lo == 0.0 && x.hi == 0.0;
}
bool finite(Interval x) noexcept
{
  return std::isfinite(x.lo) && std::isfinite(x.hi) && x.lo <= x.hi;
}
Interval operator+(Interval a, Interval b) noexcept
{
  if (zero(a)) {
    return b;
  }
  if (zero(b)) {
    return a;
  }
  return {down(a.lo + b.lo), up(a.hi + b.hi)};
}
Interval operator-(Interval a) noexcept
{
  return {-a.hi, -a.lo};
}
Interval operator-(Interval a, Interval b) noexcept
{
  return a + (-b);
}
Interval operator*(Interval a, Interval b) noexcept
{
  if (zero(a) || zero(b)) {
    return point(0.0);
  }
  const double aa = a.lo * b.lo;
  const double ab = a.lo * b.hi;
  const double ba = a.hi * b.lo;
  const double bb = a.hi * b.hi;
  return {down(std::min({aa, ab, ba, bb})), up(std::max({aa, ab, ba, bb}))};
}
Interval operator/(Interval a, Interval b) noexcept
{
  if (b.lo <= 0.0 && b.hi >= 0.0) {
    return {-kInfinity, kInfinity};
  }
  return a * Interval{down(1.0 / b.hi), up(1.0 / b.lo)};
}
Interval square(Interval a) noexcept
{
  if (zero(a)) {
    return point(0.0);
  }
  const double largest = std::max(std::abs(a.lo), std::abs(a.hi));
  const double smallest =
    a.lo <= 0.0 && a.hi >= 0.0 ? 0.0 : std::min(std::abs(a.lo), std::abs(a.hi));
  return {smallest == 0.0 ? 0.0 : down(smallest * smallest), up(largest * largest)};
}
Interval root(Interval a) noexcept
{
  if (zero(a)) {
    return a;
  }
  return {a.lo <= 0.0 ? 0.0 : down(std::sqrt(a.lo)), up(std::sqrt(a.hi))};
}
double magnitude(Interval a) noexcept
{
  return std::max(std::abs(a.lo), std::abs(a.hi));
}
Interval power(Interval a, unsigned int n) noexcept
{
  Interval result = point(1.0);
  for (unsigned int j = 0; j < n; ++j) {
    result = result * a;
  }
  return result;
}

double polynomial(const Polynomial & p, double u, unsigned int derivative = 0U) noexcept
{
  double result = 0.0;
  for (int j = 5; j >= static_cast<int>(derivative); --j) {
    double coefficient = p[static_cast<std::size_t>(j)];
    for (unsigned int k = 0; k < derivative; ++k) {
      coefficient *= static_cast<double>(j - static_cast<int>(k));
    }
    result = result * u + coefficient;
  }
  return result;
}

// Centered Taylor interval arithmetic is an enclosure, not a sample extrema estimate.
// The degree is at most five, so the Taylor expansion has no omitted remainder.
Interval polynomial_bound(
  const Polynomial & p, double first, double last, unsigned int derivative) noexcept
{
  unsigned int degree = 5U;
  for (; degree > 0U && p[degree] == 0.0; --degree) {
  }
  if (derivative > degree) {
    return point(0.0);
  }
  if (degree == 0U) {
    return point(p[0]);
  }
  const double center = first + (last - first) * 0.5;
  const Interval delta{down(first - center), up(last - center)};
  std::array<Interval, 6> shifted{};
  for (unsigned int order = derivative; order <= degree; ++order) {
    Interval value = point(0.0);
    for (int j = static_cast<int>(degree); j >= static_cast<int>(order); --j) {
      Interval coefficient = point(p[static_cast<std::size_t>(j)]);
      for (unsigned int k = 0; k < order; ++k) {
        coefficient = coefficient * point(static_cast<double>(j - static_cast<int>(k)));
      }
      value = value * point(center) + coefficient;
    }
    double factorial = 1.0;
    for (unsigned int k = 2U; k <= order - derivative; ++k) {
      factorial *= k;
    }
    shifted[order - derivative] = value / point(factorial);
  }
  Interval result = shifted[degree - derivative];
  for (int j = static_cast<int>(degree - derivative) - 1; j >= 0; --j) {
    result = result * delta + shifted[static_cast<std::size_t>(j)];
  }
  return result;
}

Polynomial hermite(double value, double d1, double d2, double target) noexcept
{
  const double change = target - value;
  return {
    value,
    d1,
    0.5 * d2,
    10.0 * change - 6.0 * d1 - 1.5 * d2,
    -15.0 * change + 8.0 * d1 + 1.5 * d2,
    6.0 * change - 3.0 * d1 - 0.5 * d2};
}

bool finite_body(const BodyVector & vector) noexcept
{
  return std::isfinite(vector[0]) && std::isfinite(vector[1]) && std::isfinite(vector[2]);
}
bool finite_polynomial(const Polynomial & p) noexcept
{
  for (double coefficient : p) {
    if (!std::isfinite(coefficient)) {
      return false;
    }
  }
  return true;
}
bool valid_time(const Reference & reference, double phase) noexcept
{
  return std::isfinite(reference.duration_s) && reference.duration_s > 0.0 &&
         std::isfinite(reference.transition_s) && reference.transition_s > 0.0 &&
         reference.transition_s <= reference.duration_s && std::isfinite(phase) && phase >= 0.0 &&
         phase <= reference.duration_s;
}

bool valid_inputs(
  const Geometry & geometry, const Seed & start, const BodyVector & target, double duration,
  const Limits & limits) noexcept
{
  if (
    !std::isfinite(duration) || duration <= 0.0 || !finite_body(start.velocity) ||
    !finite_body(start.acceleration) || !finite_body(start.jerk) || !finite_body(target) ||
    !valid_limits(limits)) {
    return false;
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & location = geometry.locations[i];
    const auto & angle = geometry.steering[i];
    const double soft_lower = angle.minimum_rad + angle.margin_rad;
    const double soft_upper = angle.maximum_rad - angle.margin_rad;
    if (
      !std::isfinite(location.x) || !std::isfinite(location.y) ||
      !std::isfinite(start.steering_angle[i]) || !std::isfinite(angle.minimum_rad) ||
      !std::isfinite(start.steering_rate[i]) || !std::isfinite(start.steering_acceleration[i]) ||
      !std::isfinite(angle.maximum_rad) || !std::isfinite(angle.margin_rad) ||
      angle.margin_rad < 0.0 || !std::isfinite(soft_lower) || !std::isfinite(soft_upper) ||
      soft_lower > soft_upper) {
      return false;
    }
  }
  return true;
}

struct Vector2
{
  double x;
  double y;
};
Vector2 wheel(const BodyVector & body, const Translation2d & location) noexcept
{
  return {body[0] - location.y * body[2], body[1] + location.x * body[2]};
}
bool aligned(Vector2 vector, double cosine, double sine) noexcept
{
  // Relative roundoff only: a small but nonzero vector is never treated as stationary.
  const double scale = std::hypot(vector.x, vector.y);
  return std::abs(vector.x * sine - vector.y * cosine) <= kRoundoff * scale;
}

BuildStatus finish_chart(double angle, detail::WheelChart & chart) noexcept
{
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  for (unsigned int count = 0; count < 5U; ++count) {
    if (chart.x[0] != 0.0 || chart.y[0] != 0.0) {
      break;
    }
    for (std::size_t j = 0; j < 5U; ++j) {
      chart.x[j] = chart.x[j + 1U];
      chart.y[j] = chart.y[j + 1U];
    }
    chart.x[5] = 0.0;
    chart.y[5] = 0.0;
    ++chart.start_order;
  }
  const Vector2 initial{chart.x[0], chart.y[0]};
  if ((initial.x == 0.0 && initial.y == 0.0) || !aligned(initial, cosine, sine)) {
    return BuildStatus::needs_reorientation;
  }
  chart.direction = initial.x * cosine + initial.y * sine < 0.0 ? -1.0 : 1.0;
  for (std::size_t j = 0; j < 6U; ++j) {
    chart.x[j] *= chart.direction;
    chart.y[j] *= chart.direction;
  }
  const double end_x = polynomial(chart.x, 1.0);
  const double end_y = polynomial(chart.y, 1.0);
  if (
    !finite_polynomial(chart.x) || !finite_polynomial(chart.y) || !std::isfinite(end_x) ||
    !std::isfinite(end_y)) {
    return BuildStatus::invalid_input;
  }
  if (end_x == 0.0 && end_y == 0.0) {
    return BuildStatus::unresolved_bounds;
  }
  const double difference =
    std::atan2(end_y * cosine - end_x * sine, end_x * cosine + end_y * sine);
  if (std::abs(difference) >= kPi - kRoundoff) {
    return BuildStatus::needs_reorientation;
  }
  // One physical chart for the complete curve, never per-sample nearest-angle selection.
  chart.angle_center = angle + 0.5 * difference;
  return BuildStatus::ready;
}

BuildStatus make_chart(
  const std::array<Vector2, 4> & data, double angle, detail::WheelChart & chart) noexcept
{
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  bool collinear = true;
  for (const auto & v : data) {
    if (!std::isfinite(v.x) || !std::isfinite(v.y)) {
      return BuildStatus::invalid_input;
    }
    collinear = collinear && aligned(v, cosine, sine);
  }
  chart.fixed_angle = angle;
  if (collinear) {
    std::array<double, 4> scalar{};
    for (std::size_t j = 0; j < data.size(); ++j) {
      scalar[j] = data[j].x * cosine + data[j].y * sine;
    }
    chart.signed_speed = hermite(scalar[0], scalar[1], scalar[2], scalar[3]);
    return finite_polynomial(chart.signed_speed) ? BuildStatus::ready : BuildStatus::invalid_input;
  }
  chart.collinear = false;
  chart.x = hermite(data[0].x, data[1].x, data[2].x, data[3].x);
  chart.y = hermite(data[0].y, data[1].y, data[2].y, data[3].y);
  if (data[3].x == 0.0 && data[3].y == 0.0) {
    // Preserve the exact Hermite terminal triple-zero identity.
    chart.end_order = 3U;
    chart.x = {
      data[0].x,
      3.0 * data[0].x + data[1].x,
      6.0 * data[0].x + 3.0 * data[1].x + 0.5 * data[2].x,
      0.0,
      0.0,
      0.0};
    chart.y = {
      data[0].y,
      3.0 * data[0].y + data[1].y,
      6.0 * data[0].y + 3.0 * data[1].y + 0.5 * data[2].y,
      0.0,
      0.0,
      0.0};
  }
  return finish_chart(angle, chart);
}

BuildStatus make_polynomial_chart(
  const std::array<Polynomial, 3> & coefficients, const Translation2d & location, double angle,
  detail::WheelChart & chart) noexcept
{
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  chart.fixed_angle = angle;
  for (std::size_t j = 0; j < 6U; ++j) {
    const auto v = wheel({coefficients[0][j], coefficients[1][j], coefficients[2][j]}, location);
    if (!std::isfinite(v.x) || !std::isfinite(v.y)) {
      return BuildStatus::invalid_input;
    }
    chart.x[j] = v.x;
    chart.y[j] = v.y;
    chart.signed_speed[j] = v.x * cosine + v.y * sine;
    chart.collinear = chart.collinear && aligned(v, cosine, sine);
  }
  if (chart.collinear) {
    return finite_polynomial(chart.signed_speed) ? BuildStatus::ready : BuildStatus::invalid_input;
  }
  // Exact leading zeros admit compatible rest starts. Unseparated interior or terminal
  // non-collinear zeros are conservatively rejected, never replaced by epsilon speed.
  return finish_chart(angle, chart);
}

void factor(const detail::WheelChart & chart, Interval u, Interval & value, Interval & d1) noexcept
{
  const Interval complement = point(1.0) - u;
  value = power(u, chart.start_order) * power(complement, chart.end_order);
  d1 = point(0.0);
  if (chart.start_order != 0U) {
    d1 = point(static_cast<double>(chart.start_order)) * power(u, chart.start_order - 1U) *
         power(complement, chart.end_order);
  }
  if (chart.end_order != 0U) {
    d1 = d1 - point(static_cast<double>(chart.end_order)) * power(u, chart.start_order) *
                power(complement, chart.end_order - 1U);
  }
}

double integer_power(double value, unsigned int exponent) noexcept
{
  double result = 1.0;
  for (unsigned int j = 0; j < exponent; ++j) {
    result *= value;
  }
  return result;
}
bool module_jet(
  const detail::WheelChart & chart, double u, double duration, ModuleJet & result) noexcept
{
  if (chart.steering_only) {
    result.angle = polynomial(chart.angle, u);
    result.angle_d1 = polynomial(chart.angle, u, 1U) / duration;
    result.angle_d2 = polynomial(chart.angle, u, 2U) / (duration * duration);
    result.angle_d3 = polynomial(chart.angle, u, 3U) / (duration * duration * duration);
    result.speed = 0.0;
    result.speed_d1 = 0.0;
  } else if (chart.collinear) {
    result.angle = chart.fixed_angle;
    result.speed = polynomial(chart.signed_speed, u);
    result.speed_d1 = polynomial(chart.signed_speed, u, 1U) / duration;
  } else {
    std::array<double, 4> x{};
    std::array<double, 4> y{};
    double time_scale = 1.0;
    for (unsigned int order = 0; order < 4U; ++order) {
      x[order] = polynomial(chart.x, u, order) / time_scale;
      y[order] = polynomial(chart.y, u, order) / time_scale;
      time_scale *= duration;
    }
    const double norm = std::hypot(x[0], y[0]);
    const double radial = x[0] * x[1] + y[0] * y[1];
    const double r2 = norm * norm;
    const double cross = x[0] * y[1] - y[0] * x[1];
    const double cross1 = x[0] * y[2] - y[0] * x[2];
    const double cross2 = x[1] * y[2] + x[0] * y[3] - y[1] * x[2] - y[0] * x[3];
    const double radial1 = x[1] * x[1] + y[1] * y[1] + x[0] * x[2] + y[0] * y[2];
    const double cosine = std::cos(chart.angle_center);
    const double sine = std::sin(chart.angle_center);
    const double forward = x[0] * cosine + y[0] * sine;
    if (!(norm > 0.0) || !(forward > 0.0)) {
      return false;
    }
    result.angle = chart.angle_center + std::atan2(y[0] * cosine - x[0] * sine, forward);
    result.angle_d1 = cross / r2;
    result.angle_d2 = cross1 / r2 - 2.0 * cross * radial / (r2 * r2);
    result.angle_d3 = cross2 / r2 - (4.0 * cross1 * radial + 2.0 * cross * radial1) / (r2 * r2) +
                      8.0 * cross * radial * radial / (r2 * r2 * r2);
    const double f = integer_power(u, chart.start_order) * integer_power(1.0 - u, chart.end_order);
    double f1 = 0.0;
    if (chart.start_order != 0U) {
      f1 += chart.start_order * integer_power(u, chart.start_order - 1U) *
            integer_power(1.0 - u, chart.end_order);
    }
    if (chart.end_order != 0U) {
      f1 -= chart.end_order * integer_power(u, chart.start_order) *
            integer_power(1.0 - u, chart.end_order - 1U);
    }
    result.speed = chart.direction * f * norm;
    result.speed_d1 = chart.direction * (f1 / duration * norm + f * radial / norm);
  }
  return std::isfinite(result.angle) && std::isfinite(result.angle_d1) &&
         std::isfinite(result.angle_d2) && std::isfinite(result.angle_d3) &&
         std::isfinite(result.speed) && std::isfinite(result.speed_d1);
}

bool module_bound(
  const detail::WheelChart & chart, double first, double last, double duration,
  ModuleBounds & result) noexcept
{
  if (chart.steering_only) {
    Interval time_scale = point(1.0);
    for (unsigned int order = 0; order < 4U; ++order) {
      const Interval bound = polynomial_bound(chart.angle, first, last, order) / time_scale;
      if (!finite(bound)) {
        return false;
      }
      if (order == 0U) {
        result.minimum_angle = bound.lo;
        result.maximum_angle = bound.hi;
      } else {
        result.steering_derivatives[order - 1U] = magnitude(bound);
      }
      time_scale = time_scale * point(duration);
    }
    result.wheel_derivatives = {0.0, 0.0};
    return true;
  }
  if (chart.collinear) {
    result.minimum_angle = chart.fixed_angle;
    result.maximum_angle = chart.fixed_angle;
    for (unsigned int order = 0; order < 2U; ++order) {
      const Interval bound = polynomial_bound(chart.signed_speed, first, last, order) /
                             point(order == 0U ? 1.0 : duration);
      if (!finite(bound)) {
        return false;
      }
      result.wheel_derivatives[order] = magnitude(bound);
    }
    return std::isfinite(chart.fixed_angle);
  }
  if (chart.start_order + chart.end_order > 5U) {
    return false;
  }
  std::array<Interval, 4> x{};
  std::array<Interval, 4> y{};
  Interval time_scale = point(1.0);
  for (unsigned int order = 0; order < 4U; ++order) {
    x[order] = polynomial_bound(chart.x, first, last, order) / time_scale;
    y[order] = polynomial_bound(chart.y, first, last, order) / time_scale;
    if (!finite(x[order]) || !finite(y[order])) {
      return false;
    }
    time_scale = time_scale * point(duration);
  }
  // A strictly positive projection proves nonzero direction and a single <pi angle chart.
  const double cosine = std::cos(chart.angle_center);
  const double sine = std::sin(chart.angle_center);
  const Interval c{down(cosine), up(cosine)};
  const Interval s{down(sine), up(sine)};
  const Interval forward = x[0] * c + y[0] * s;
  const Interval lateral = y[0] * c - x[0] * s;
  if (!(forward.lo > 0.0)) {
    return false;
  }
  const Interval ratio = lateral / forward;
  result.minimum_angle = down(chart.angle_center + down(std::atan(ratio.lo)));
  result.maximum_angle = up(chart.angle_center + up(std::atan(ratio.hi)));
  const Interval r2 = square(x[0]) + square(y[0]);
  if (!(r2.lo > 0.0)) {
    return false;
  }
  const Interval norm = root(r2);
  const Interval radial = x[0] * x[1] + y[0] * y[1];
  const Interval cross = x[0] * y[1] - y[0] * x[1];
  const Interval cross1 = x[0] * y[2] - y[0] * x[2];
  const Interval cross2 = x[1] * y[2] + x[0] * y[3] - y[1] * x[2] - y[0] * x[3];
  const Interval radial1 = square(x[1]) + square(y[1]) + x[0] * x[2] + y[0] * y[2];
  const Interval r4 = square(r2);
  const std::array<Interval, 3> derivatives{
    cross / r2, cross1 / r2 - point(2.0) * cross * radial / r4,
    cross2 / r2 - (point(4.0) * cross1 * radial + point(2.0) * cross * radial1) / r4 +
      point(8.0) * cross * square(radial) / (r4 * r2)};
  for (std::size_t order = 0; order < derivatives.size(); ++order) {
    if (!finite(derivatives[order])) {
      return false;
    }
    result.steering_derivatives[order] = magnitude(derivatives[order]);
  }
  Interval f{};
  Interval f1{};
  factor(chart, {first, last}, f, f1);
  const Interval speed = f * norm;
  const Interval acceleration = f1 / point(duration) * norm + f * radial / norm;
  if (!finite(speed) || !finite(acceleration)) {
    return false;
  }
  result.wheel_derivatives = {magnitude(speed), magnitude(acceleration)};
  return std::isfinite(result.minimum_angle) && std::isfinite(result.maximum_angle);
}

bool roundoff_equal(double a, double b) noexcept
{
  return std::abs(a - b) <= kRoundoff * std::max({1.0, std::abs(a), std::abs(b)});
}

bool finite_jet(const ReferenceJet & jet) noexcept
{
  if (
    !finite_body(jet.velocity) || !finite_body(jet.velocity_d1) || !finite_body(jet.velocity_d2)) {
    return false;
  }
  for (const auto & module : jet.modules) {
    if (
      !std::isfinite(module.angle) || !std::isfinite(module.angle_d1) ||
      !std::isfinite(module.angle_d2) || !std::isfinite(module.angle_d3) ||
      !std::isfinite(module.speed) || !std::isfinite(module.speed_d1)) {
      return false;
    }
  }
  return true;
}

bool terminal_bounds(const Reference & reference, ReferenceBounds & result) noexcept
{
  const auto & terminal = reference.terminal;
  if (!finite_jet(terminal)) {
    return false;
  }
  const std::array<BodyVector, 3> body{
    terminal.velocity, terminal.velocity_d1, terminal.velocity_d2};
  for (std::size_t order = 0; order < body.size(); ++order) {
    const Interval planar = root(square(point(body[order][0])) + square(point(body[order][1])));
    const Interval equivalent =
      root(square(planar) + square(point(body[order][2]) * point(reference.rotation_radius_m)));
    if (!finite(planar) || !finite(equivalent)) {
      return false;
    }
    result.planar[order] = planar.hi;
    result.angular[order] = std::abs(body[order][2]);
    result.equivalent[order] = equivalent.hi;
  }
  result.centripetal = up(result.angular[0] * result.planar[0]);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & jet = terminal.modules[i];
    auto & bound = result.modules[i];
    bound.minimum_angle = jet.angle;
    bound.maximum_angle = jet.angle;
    bound.steering_derivatives = {
      std::abs(jet.angle_d1), std::abs(jet.angle_d2), std::abs(jet.angle_d3)};
    bound.wheel_derivatives = {std::abs(jet.speed), std::abs(jet.speed_d1)};
  }
  return true;
}

// Polynomial and wheel charts only; the envelope and stopping reserve are not certified yet.
BuildStatus prepare_common_reference(
  const Geometry & geometry, const Seed & start, const BodyVector & target, double transition_s,
  const Limits & limits, Reference & reference) noexcept
{
  if (!valid_inputs(geometry, start, target, transition_s, limits)) {
    return BuildStatus::invalid_input;
  }
  reference = Reference{};
  reference.geometry = geometry;
  reference.duration_s = transition_s;
  reference.transition_s = transition_s;
  reference.terminal.velocity = target;
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    reference.velocity_coefficients[axis] = hermite(
      start.velocity[axis], start.acceleration[axis] * transition_s,
      start.jerk[axis] * transition_s * transition_s, target[axis]);
    if (!finite_polynomial(reference.velocity_coefficients[axis])) {
      return BuildStatus::invalid_input;
    }
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & location = geometry.locations[i];
    const auto & steering = geometry.steering[i];
    const double angle = start.steering_angle[i];
    if (
      angle < steering.minimum_rad + steering.margin_rad ||
      angle > steering.maximum_rad - steering.margin_rad) {
      return BuildStatus::steering_limit;
    }
    reference.rotation_radius_m =
      std::max(reference.rotation_radius_m, std::hypot(location.x, location.y));
    std::array<Vector2, 4> data{
      wheel(start.velocity, location), wheel(start.acceleration, location),
      wheel(start.jerk, location), wheel(target, location)};
    data[1].x *= transition_s;
    data[1].y *= transition_s;
    data[2].x *= transition_s * transition_s;
    data[2].y *= transition_s * transition_s;
    const auto status = make_chart(data, angle, reference.wheel_charts[i]);
    if (status != BuildStatus::ready) {
      return status;
    }
    const auto & chart = reference.wheel_charts[i];
    ModuleJet initial{};
    if (!module_jet(chart, 0.0, transition_s, initial)) {
      return BuildStatus::unresolved_bounds;
    }
    if (
      !roundoff_equal(initial.angle_d1, start.steering_rate[i]) ||
      !roundoff_equal(initial.angle_d2, start.steering_acceleration[i])) {
      return BuildStatus::needs_reorientation;
    }
    // At a non-collinear terminal zero, body derivatives do not determine the
    // steering derivatives. A constant-twist hold cannot freeze that direction.
    if (!chart.collinear && data[3].x == 0.0 && data[3].y == 0.0) {
      return BuildStatus::needs_reorientation;
    }
    ModuleJet endpoint{};
    if (!module_jet(chart, 1.0, transition_s, endpoint)) {
      return BuildStatus::unresolved_bounds;
    }
    auto & terminal = reference.terminal.modules[i];
    terminal.angle = endpoint.angle;
    terminal.speed = data[3].x * std::cos(terminal.angle) + data[3].y * std::sin(terminal.angle);
  }
  return BuildStatus::ready;
}

// A sampled value clearly above a limit proves that the conservative envelope exceeds it too.
bool clearly_above(double value, double limit) noexcept
{
  return !(std::abs(value) <= limit * (1.0 + 1e-9) + 1e-12);
}
}  // namespace

bool sampled_admissible(
  const Geometry & geometry, const Seed & start, const BodyVector & target, double transition_s,
  const Limits & limits) noexcept
{
  Reference reference;
  if (
    prepare_common_reference(geometry, start, target, transition_s, limits, reference) !=
    BuildStatus::ready) {
    return false;
  }
  constexpr int kSamples = 32;
  for (int k = 0; k <= kSamples; ++k) {
    ReferenceJet jet;
    if (!evaluate_reference(reference, transition_s * k / kSamples, jet)) {
      return false;
    }
    const double equivalent_jerk = std::hypot(
      std::hypot(jet.velocity_d2[0], jet.velocity_d2[1]),
      reference.rotation_radius_m * jet.velocity_d2[2]);
    const double planar_speed = std::hypot(jet.velocity[0], jet.velocity[1]);
    if (
      clearly_above(planar_speed, limits.linear_speed) ||
      clearly_above(jet.velocity[2], limits.angular_speed) ||
      clearly_above(
        std::hypot(jet.velocity_d1[0], jet.velocity_d1[1]), limits.linear_acceleration) ||
      clearly_above(jet.velocity_d1[2], limits.angular_acceleration) ||
      clearly_above(equivalent_jerk, limits.equivalent_jerk) ||
      clearly_above(planar_speed * jet.velocity[2], limits.centripetal_acceleration)) {
      return false;
    }
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      const auto & m = jet.modules[i];
      const auto & cap = limits.modules[i];
      const auto & angle = geometry.steering[i];
      if (
        clearly_above(m.angle_d1, cap.steering_speed) ||
        clearly_above(m.angle_d2, cap.steering_acceleration) ||
        clearly_above(m.angle_d3, cap.steering_jerk) || clearly_above(m.speed, cap.wheel_speed) ||
        clearly_above(m.speed_d1, cap.wheel_acceleration) ||
        m.angle < angle.minimum_rad + angle.margin_rad - 1e-12 ||
        m.angle > angle.maximum_rad - angle.margin_rad + 1e-12) {
        return false;
      }
    }
  }
  return true;
}

BuildResult generate_common_reference(
  const Geometry & geometry, const Seed & start, const BodyVector & target, double transition_s,
  const Limits & limits) noexcept
{
  Reference reference;
  const auto prepared =
    prepare_common_reference(geometry, start, target, transition_s, limits, reference);
  if (prepared != BuildStatus::ready) {
    return {prepared, std::nullopt};
  }
  if (
    !bound_reference(reference, 0.0, transition_s, reference.envelope) ||
    !terminal_bounds(reference, reference.tail_envelope)) {
    return {BuildStatus::unresolved_bounds, std::nullopt};
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & angle = geometry.steering[i];
    if (
      reference.envelope.modules[i].minimum_angle < angle.minimum_rad + angle.margin_rad ||
      reference.envelope.modules[i].maximum_angle > angle.maximum_rad - angle.margin_rad) {
      return {BuildStatus::steering_limit, std::nullopt};
    }
  }
  if (!track_admitted(reference.envelope, limits)) {
    return {BuildStatus::dynamic_limit, std::nullopt};
  }
  const auto stopping = conservative_stop_duration(reference.envelope, limits);
  if (!stopping || !std::isfinite(*stopping) || *stopping < 0.0) {
    return {BuildStatus::outside_stop_domain, std::nullopt};
  }
  reference.duration_s = *stopping == 0.0 ? transition_s : up(transition_s + up(*stopping * 0.5));
  if (!std::isfinite(reference.duration_s)) {
    return {BuildStatus::outside_stop_domain, std::nullopt};
  }
  reference.track_end_s = transition_s;
  return {BuildStatus::ready, reference};
}

BuildStatus prepare_polynomial_reference(
  const Geometry & geometry, const PolynomialSegment & segment, const Limits & limits,
  Reference & output) noexcept
{
  Seed start{};
  start.steering_angle = segment.steering_angle;
  start.steering_rate = segment.steering_rate;
  start.steering_acceleration = segment.steering_acceleration;
  if (!valid_inputs(geometry, start, {}, segment.duration_s, limits)) {
    return BuildStatus::invalid_input;
  }
  Reference reference{};
  reference.geometry = geometry;
  reference.duration_s = segment.duration_s;
  reference.transition_s = segment.duration_s;
  reference.track_end_s = segment.duration_s;
  reference.velocity_coefficients = segment.velocity_coefficients;
  const bool steer = segment.kind == PolynomialSegment::Kind::steer;
  if (!steer && segment.kind != PolynomialSegment::Kind::motion) {
    return BuildStatus::invalid_input;
  }
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    const auto & p = reference.velocity_coefficients[axis];
    if (!finite_polynomial(p)) {
      return BuildStatus::invalid_input;
    }
    // A STEER segment never rolls a wheel; a MOTION segment carries no steering polynomial.
    if (steer && std::any_of(p.begin(), p.end(), [](double c) { return c != 0.0; })) {
      return BuildStatus::invalid_input;
    }
    reference.terminal.velocity[axis] = polynomial(p, 1.0);
    reference.terminal.velocity_d1[axis] = polynomial(p, 1.0, 1U) / segment.duration_s;
    reference.terminal.velocity_d2[axis] =
      polynomial(p, 1.0, 2U) / segment.duration_s / segment.duration_s;
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & location = geometry.locations[i];
    reference.rotation_radius_m =
      std::max(reference.rotation_radius_m, std::hypot(location.x, location.y));
    auto & chart = reference.wheel_charts[i];
    const auto & angle = segment.steering_coefficients[i];
    if (
      !finite_polynomial(angle) ||
      (!steer && std::any_of(angle.begin(), angle.end(), [](double c) { return c != 0.0; }))) {
      return BuildStatus::invalid_input;
    }
    if (steer) {
      chart = detail::WheelChart{};
      chart.collinear = false;
      chart.steering_only = true;
      chart.angle = angle;
      chart.fixed_angle = angle[0];
    } else {
      const auto status = make_polynomial_chart(
        reference.velocity_coefficients, location, segment.steering_angle[i], chart);
      if (status != BuildStatus::ready) {
        return status;
      }
    }
    ModuleJet initial{};
    if (
      !module_jet(chart, 0.0, segment.duration_s, initial) ||
      !module_jet(chart, 1.0, segment.duration_s, reference.terminal.modules[i])) {
      return BuildStatus::unresolved_bounds;
    }
    if (
      !roundoff_equal(initial.angle, segment.steering_angle[i]) ||
      !roundoff_equal(initial.angle_d1, segment.steering_rate[i]) ||
      !roundoff_equal(initial.angle_d2, segment.steering_acceleration[i])) {
      return BuildStatus::needs_reorientation;
    }
  }
  output = reference;
  return BuildStatus::ready;
}

bool evaluate_reference(const Reference & reference, double phase_s, ReferenceJet & output) noexcept
{
  if (!valid_time(reference, phase_s)) {
    return false;
  }
  if (phase_s >= reference.transition_s) {
    if (!finite_jet(reference.terminal)) {
      return false;
    }
    output = reference.terminal;
    return true;
  }
  const double u = phase_s / reference.transition_s;
  ReferenceJet result{};
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    const auto & p = reference.velocity_coefficients[axis];
    result.velocity[axis] = polynomial(p, u);
    result.velocity_d1[axis] = polynomial(p, u, 1U) / reference.transition_s;
    result.velocity_d2[axis] =
      polynomial(p, u, 2U) / reference.transition_s / reference.transition_s;
  }
  if (
    !finite_body(result.velocity) || !finite_body(result.velocity_d1) ||
    !finite_body(result.velocity_d2)) {
    return false;
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    if (
      reference.wheel_charts[i].start_order + reference.wheel_charts[i].end_order > 5U ||
      !module_jet(reference.wheel_charts[i], u, reference.transition_s, result.modules[i])) {
      return false;
    }
  }
  output = result;
  return true;
}

bool bound_reference(
  const Reference & reference, double first_s, double last_s, ReferenceBounds & output) noexcept
{
  if (
    !valid_time(reference, first_s) || !valid_time(reference, last_s) || first_s > last_s ||
    !std::isfinite(reference.rotation_radius_m) || reference.rotation_radius_m < 0.0) {
    return false;
  }
  const double first = std::min(first_s, reference.transition_s) / reference.transition_s;
  const double last = std::min(last_s, reference.transition_s) / reference.transition_s;
  ReferenceBounds result{};
  for (auto & module : result.modules) {
    module.minimum_angle = kInfinity;
    module.maximum_angle = -kInfinity;
  }
  if (last_s >= reference.transition_s) {
    if (!terminal_bounds(reference, result)) {
      return false;
    }
    if (first_s >= reference.transition_s) {
      output = result;
      return true;
    }
  }
  // A fixed work budget; failure to separate a zero or chart boundary is not admission.
  bool constant = true;
  for (const auto & p : reference.velocity_coefficients) {
    for (std::size_t j = 1; j < p.size(); ++j) {
      constant = constant && p[j] == 0.0;
    }
  }
  for (const auto & chart : reference.wheel_charts) {
    constant = constant && chart.collinear;
    for (std::size_t j = 1; j < chart.signed_speed.size(); ++j) {
      constant = constant && chart.signed_speed[j] == 0.0;
    }
  }
  const unsigned int pieces = first == last || constant ? 1U : kBoundPieces;
  double left = first;
  for (unsigned int piece = 0; piece < pieces; ++piece) {
    const double right = piece + 1U == pieces
                           ? last
                           : first + (last - first) * (static_cast<double>(piece + 1U) / pieces);
    Interval time_scale = point(1.0);
    for (unsigned int order = 0; order < 3U; ++order) {
      std::array<Interval, 3> body{};
      for (std::size_t axis = 0; axis < 3U; ++axis) {
        body[axis] =
          polynomial_bound(reference.velocity_coefficients[axis], left, right, order) / time_scale;
        if (!finite(body[axis])) {
          return false;
        }
      }
      const Interval planar = root(square(body[0]) + square(body[1]));
      const Interval equivalent =
        root(square(planar) + square(body[2] * point(reference.rotation_radius_m)));
      if (!finite(planar) || !finite(equivalent)) {
        return false;
      }
      result.planar[order] = std::max(result.planar[order], planar.hi);
      result.angular[order] = std::max(result.angular[order], magnitude(body[2]));
      result.equivalent[order] = std::max(result.equivalent[order], equivalent.hi);
      if (order == 0U) {
        // Per piece, so a slowing turn is not charged its peak speed times its peak yaw rate.
        result.centripetal = std::max(result.centripetal, up(magnitude(body[2]) * planar.hi));
      }
      time_scale = time_scale * point(reference.transition_s);
    }
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      ModuleBounds module{};
      if (!module_bound(reference.wheel_charts[i], left, right, reference.transition_s, module)) {
        return false;
      }
      auto & aggregate = result.modules[i];
      aggregate.minimum_angle = std::min(aggregate.minimum_angle, module.minimum_angle);
      aggregate.maximum_angle = std::max(aggregate.maximum_angle, module.maximum_angle);
      for (std::size_t order = 0; order < 3U; ++order) {
        aggregate.steering_derivatives[order] =
          std::max(aggregate.steering_derivatives[order], module.steering_derivatives[order]);
      }
      for (std::size_t order = 0; order < 2U; ++order) {
        aggregate.wheel_derivatives[order] =
          std::max(aggregate.wheel_derivatives[order], module.wheel_derivatives[order]);
      }
    }
    left = right;
  }
  output = result;
  return true;
}

bool sample_reference(const Reference & reference, const Phase & phase, Sample & output) noexcept
{
  if (
    !std::isfinite(phase.rate) || phase.rate < 0.0 || !std::isfinite(phase.acceleration) ||
    !std::isfinite(phase.jerk)) {
    return false;
  }
  ReferenceJet jet{};
  if (!evaluate_reference(reference, phase.position_s, jet)) {
    return false;
  }
  Sample result{};
  const double rho = phase.rate;
  const double rho2 = rho * rho;
  const double rho3 = rho2 * rho;
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    result.velocity[axis] = rho * jet.velocity[axis];
    result.acceleration[axis] =
      rho2 * jet.velocity_d1[axis] + phase.acceleration * jet.velocity[axis];
    result.jerk[axis] = rho3 * jet.velocity_d2[axis] +
                        3.0 * rho * phase.acceleration * jet.velocity_d1[axis] +
                        phase.jerk * jet.velocity[axis];
  }
  if (
    !finite_body(result.velocity) || !finite_body(result.acceleration) ||
    !finite_body(result.jerk)) {
    return false;
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & module = jet.modules[i];
    result.steering_angle[i] = module.angle;
    result.steering_rate[i] = rho * module.angle_d1;
    result.steering_acceleration[i] = rho2 * module.angle_d2 + phase.acceleration * module.angle_d1;
    result.steering_jerk[i] = rho3 * module.angle_d3 +
                              3.0 * rho * phase.acceleration * module.angle_d2 +
                              phase.jerk * module.angle_d1;
    result.wheel_speed[i] = rho * module.speed;
    result.wheel_acceleration[i] = rho2 * module.speed_d1 + phase.acceleration * module.speed;
    if (
      !std::isfinite(result.steering_rate[i]) || !std::isfinite(result.steering_acceleration[i]) ||
      !std::isfinite(result.steering_jerk[i]) || !std::isfinite(result.wheel_speed[i]) ||
      !std::isfinite(result.wheel_acceleration[i])) {
      return false;
    }
  }
  output = result;
  return true;
}
}  // namespace ctrl_swerve::coordinated
