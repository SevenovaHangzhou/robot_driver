#include "ctrl_swerve/path_stop.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
using Ramp = PathStop::Ramp;
using Span = PathStop::Span;

Ramp advance(const Ramp & start, double dt) noexcept
{
  const double a = start.acceleration, j = start.jerk;
  return {start.start_s + dt,
    start.distance + dt * (start.speed + dt * (a / 2 + dt * j / 6)),
    start.speed + dt * (a + dt * j / 2), a + dt * j, j};
}

// Integrate -J, optional constant deceleration, +J. Preserve positive acceleration
// at the handoff, but remove it immediately at the available jerk limit.
bool brake(PathStop & stop, double speed, double a, double cap, double j, Ramp & end) noexcept
{
  if (!(speed > 0 && cap > 0 && j > 0) || std::abs(a) > cap ||
    (a < 0 && speed < a * a / (2 * j))) {return false;}
  const double peak = std::min(cap, std::sqrt(j * speed + a * a / 2));
  const double coast = std::max(0., (speed + (a * a / 2 - peak * peak) / j) / peak);
  auto & ramp = stop.ramps;
  ramp[0] = {0, 0, speed, a, -j};
  ramp[1] = advance(ramp[0], (a + peak) / j);
  ramp[1].jerk = 0;
  ramp[2] = advance(ramp[1], coast);
  ramp[2].jerk = j;
  end = advance(ramp[2], peak / j);
  stop.duration_s = end.start_s;
  return std::isfinite(end.distance) && end.distance > 0 && std::isfinite(stop.duration_s);
}

double dot(const BodyVector & x, const BodyVector & y, double r) noexcept
{
  return x[0] * y[0] + x[1] * y[1] + (r * x[2]) * (r * y[2]);
}

double norm(const BodyVector & x, double r) noexcept
{
  return std::sqrt(dot(x, x, r));
}

double rate(const Reference & ref, double s) noexcept
{
  const double t = std::min(s / ref.transition_s, 1.);
  BodyVector v{};
  for (std::size_t i = 0; i < v.size(); ++i) {
    const auto & p = ref.velocity_coefficients[i];
    v[i] = p[5];
    for (int k = 4; k >= 0; --k) {v[i] = v[i] * t + p[k];}
  }
  return norm(v, ref.rotation_radius_m);
}

// Fixed Gauss-Legendre rule. A sign-preserving straight quintic integrates exactly.
double length(const Reference & ref, double first, double last) noexcept
{
  constexpr double nodes[] = {.1834346424956498, .525532409916329, .7966664774136267,
    .9602898564975363};
  constexpr double weights[] = {.362683783378362, .3137066458778873, .2223810344533745,
    .1012285362903763};
  const double mid = (last + first) / 2, h = (last - first) / 2;
  double sum = 0;
  for (unsigned i = 0; i < 4; ++i) {
    const double dx = h * nodes[i];
    sum += weights[i] * (rate(ref, mid - dx) + rate(ref, mid + dx));
  }
  return h * sum;
}

// Bracketed Newton iteration. Never extrapolate past a span or feed a zero norm to a divisor.
bool invert(const Reference & ref, const Span & span, double distance, double & s) noexcept
{
  double lo = span.first_s, hi = span.last_s;
  if (distance <= 0) {s = lo; return true;}
  if (distance >= span.length) {s = hi; return true;}
  s = lo + (hi - lo) * (distance / span.length);
  for (unsigned n = 0; n < 32; ++n) {
    const double error = length(ref, span.first_s, s) - distance;
    if (!std::isfinite(error)) {return false;}
    if (std::abs(error) <= 32 * std::numeric_limits<double>::epsilon() * distance) {return true;}
    if (error > 0) {hi = s;} else {lo = s;}
    const double u = rate(ref, s);
    const double next = u > 0 ? s - error / u : lo;
    if (next == s && u > 0) {return true;}
    s = next > lo && next < hi ? next : (lo + hi) / 2;
  }
  return std::abs(length(ref, span.first_s, s) - distance) <= 1e-12 * span.length;
}

// Detect fixed direction including pure spin and the zero-speed launch of a straight ramp.
// Nonnegative Bernstein coefficients of the projection exclude a reversal inside the span.
bool fixed_direction(const Reference & ref, double first, double last, const BodyVector & v) noexcept
{
  if (!std::all_of(ref.wheel_charts.begin(), ref.wheel_charts.end(),
    [](const auto & w) {return w.collinear;})) {return false;}
  const double r = ref.rotation_radius_m;
  Polynomial p{};
  for (std::size_t k = 0; k < p.size(); ++k) {
    BodyVector c{};
    for (unsigned i = 0; i < 3; ++i) {c[i] = ref.velocity_coefficients[i][k];}
    p[k] = dot(v, c, r);
    for (unsigned i = 0; i < 3; ++i) {
      for (unsigned m = i + 1; m < 3; ++m) {
        const double left = c[i] * v[m], right = c[m] * v[i];
        // Apply the same relative roundoff criterion as the wheel charts. Scaling
        // all three components of a constant screw does not preserve bit equality.
        if (std::abs(left - right) > 128 * std::numeric_limits<double>::epsilon() *
          std::max(std::abs(left), std::abs(right))) {return false;}
      }
    }
  }
  const double start = first / ref.transition_s, width = (last - first) / ref.transition_s;
  for (unsigned k = 1; k <= 5; ++k) {
    for (unsigned j = 5; j >= k; --j) {p[j - 1] += start * p[j];}
  }
  for (unsigned k = 0; k <= 5; ++k) {
    double b = p[0], weight = 1;
    for (unsigned j = 1; j <= k; ++j) {
      weight *= width * (k + 1 - j) / (6 - j);
      b += p[j] * weight;
    }
    if (!(b >= 0)) {return false;}
  }
  return true;
}

struct Demand
{
  double speed, acceleration, jerk;
};

// Tighten the speed bound after the initial rise. A bracket below the requested
// distance gives an upper bound on speed throughout the rest of the stop.
double remaining_speed(const PathStop & stop, double distance, double peak) noexcept
{
  if (distance <= 0) {return peak;}
  const auto & ramps = stop.ramps;
  const unsigned i = distance < ramps[1].distance ? 0 : (distance < ramps[2].distance ? 1 : 2);
  const auto & start = ramps[i];
  double lo = i == 0 ? std::max(0., -start.acceleration / start.jerk) : 0.;
  if (advance(start, lo).distance >= distance) {return peak;}
  double hi = (i < 2 ? ramps[i + 1].start_s : stop.duration_s) - start.start_s;
  for (unsigned n = 0; n < 12; ++n) {
    const double t = (lo + hi) / 2;
    if (advance(start, t).distance <= distance) {lo = t;} else {hi = t;}
  }
  return std::max(0., advance(start, lo).speed);
}

// The time derivative of the reference jerk is quadratic. Bound its Taylor
// expansion about the midpoint without running interval admission on the RT path.
double local_jerk(const Reference & ref, const ReferenceJet & jet, double mid, double h) noexcept
{
  const double t = ref.transition_s, u = mid / t;
  BodyVector snap{};
  for (unsigned i = 0; i < 3; ++i) {
    const auto & p = ref.velocity_coefficients[i];
    snap[i] = (std::abs(6 * p[3] + u * (24 * p[4] + 60 * u * p[5])) +
      h / t * (std::abs(24 * p[4] + 120 * u * p[5]) + h / t * std::abs(60 * p[5]))) /
      (t * t * t);
  }
  return std::min(ref.envelope.equivalent[2], norm(jet.velocity_d2, ref.rotation_radius_m) +
    h * norm(snap, ref.rotation_radius_m));
}

// D = V / |V|, l = equivalent distance. Bound D_l, D_ll and steering derivatives
// over the traversed interval using the admitted time-derivative envelopes.
bool fits(const Reference & ref, double first, double last, const Demand & demand,
  const Limits & limits) noexcept
{
  const double r = ref.rotation_radius_m;
  const double mid = (first + last) / 2, h = (last - first) / 2;
  ReferenceJet jet{};
  if (!evaluate_reference(ref, mid, jet)) {return false;}
  const double u = norm(jet.velocity, r);
  if (!(u > 0)) {return false;}
  const bool fixed = fixed_direction(ref, first, last, jet.velocity);
  const double j = local_jerk(ref, jet, mid, h);
  const double a = std::min(ref.envelope.equivalent[1], norm(jet.velocity_d1, r) + h * j);
  const double low = fixed ? u : u - h * a;
  if (!(low > 0)) {return false;}
  const double tangential = dot(jet.velocity, jet.velocity_d1, r) / (u * u);
  BodyVector normal{};
  for (unsigned i = 0; i < 3; ++i) {
    normal[i] = jet.velocity_d1[i] - tangential * jet.velocity[i];
  }
  // |V x V'| has derivative bounded by |V| |V''|, including on a falling ramp.
  const double k = fixed ? 0 : std::min(a, (u * norm(normal, r) + h * (u + h * a) * j) / low) /
    (low * low);
  const double k2 = fixed ? 0 : (j / low + 3 * a * k) / (low * low) + k * k;
  const double v = demand.speed, v2 = v * v, v3 = v2 * v;
  const double da = v2 * k;
  const double dj = 3 * v * demand.acceleration * k + v3 * k2;
  if (!(std::hypot(demand.acceleration, da) <= limits.linear_deceleration &&
    demand.jerk + dj <= limits.braking_jerk)) {return false;}
  const double planar = std::min(1., (std::hypot(jet.velocity[0], jet.velocity[1]) +
    (fixed ? 0 : h * a)) / low) * v;
  const double angular = std::min(1., (r * std::abs(jet.velocity[2]) +
    (fixed ? 0 : h * a)) / low) * v / r;
  if (!(planar <= limits.linear_speed && angular <= limits.angular_speed &&
    planar * angular <= limits.centripetal_acceleration)) {return false;}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & m = limits.modules[i];
    const auto & loc = ref.geometry.locations[i];
    const double gain = std::hypot(1., std::hypot(loc.x, loc.y) / r);
    const auto & bounds = ref.envelope.modules[i];
    const auto & steer = bounds.steering_derivatives;
    const double accel = std::min(steer[1], std::abs(jet.modules[i].angle_d2) + h * steer[2]);
    const double slew_bound = std::min(steer[0], std::abs(jet.modules[i].angle_d1) + h * accel);
    const double s1 = fixed ? 0 : slew_bound / low;
    const double s2 = fixed ? 0 : (accel + s1 * a) / (low * low);
    const double s3 = fixed ? 0 : (steer[2] + 3 * s2 * (u + h * a) * a +
      s1 * (j + a * a / low)) / (low * low * low);
    const double slew = s1 * v;
    const double ratio = std::min(gain, (std::abs(jet.modules[i].speed) +
      (fixed ? 0 : h * bounds.wheel_derivatives[1])) / low);
    // w'' = heading . wheel_vector'' + w * steering_rate^2. Keep the signed-wheel
    // jerk inside the shared brake budget, including at individual wheel reversals.
    if (!(slew <= m.steering_speed && s2 * v2 + s1 * demand.acceleration <=
      m.steering_braking_acceleration && s3 * v3 + 3 * s2 * v * demand.acceleration +
      s1 * demand.jerk <= m.steering_braking_jerk && ratio * v <= m.wheel_speed &&
      ratio * demand.acceleration + gain * da <= m.wheel_acceleration &&
      ratio * (demand.jerk + v * slew * slew) + gain * dj <= limits.braking_jerk))
    {return false;}
  }
  return true;
}

bool cover(const Trajectory & path, std::size_t index, const Limits & limits,
  const Demand & demand, double distance, PathStop & stop) noexcept
{
  stop.count = 0;
  double done = 0;
  for (std::size_t i = index; i < path.count; ++i) {
    const auto & ref = path.segments[i];
    if (ref.wheel_charts[0].steering_only) {return false;}
    const double base = i ? path.segment_end_s[i - 1] : 0.;
    Span & span = stop.spans[stop.count++];
    span = {i, i == index ? stop.initial_phase_s - base : 0., ref.duration_s, done, 0.};
    span.length = length(ref, span.first_s, span.last_s);
    if (!std::isfinite(span.length) || !(span.length > 0)) {return false;}
    const bool final = done + span.length >= distance;
    double last = span.last_s;
    if (final && !invert(ref, span, distance - done, last)) {return false;}
    if (!fits(ref, span.first_s, last, demand, limits)) {
      // A single interval can lose the positive lower speed bound on a bend.
      // Refine once, with a fixed bound on the number of derivative checks.
      constexpr unsigned parts = 8;
      for (unsigned n = 0; n < parts; ++n) {
        const double step = (last - span.first_s) / parts;
        const double first = span.first_s + n * step;
        auto local = demand;
        local.speed = remaining_speed(stop, done + length(ref, span.first_s, first), demand.speed);
        if (!fits(ref, first, span.first_s + (n + 1) * step, local, limits)) {return false;}
      }
    }
    if (final) {
      stop.end_phase_s = std::min(base + last, path.segment_end_s[i]);
      return true;
    }
    done += span.length;
  }
  return false;
}

bool steer_stop(const Trajectory & path, std::size_t index, const Limits & limits,
  PathStop & stop) noexcept
{
  double duration = 0;
  for (std::size_t i = index; i < path.count; ++i) {
    const auto & ref = path.segments[i];
    if (!ref.wheel_charts[0].steering_only) {break;}
    const auto time = conservative_stop_duration(ref.envelope, limits);
    if (!time) {return false;}
    duration = std::max(duration, *time);
    stop.end_phase_s = path.segment_end_s[i];
  }
  stop.steering = {stop.initial_phase_s, duration};
  stop.duration_s = duration;
  if (stop.initial_phase_s + duration / 2 <= stop.end_phase_s) {
    stop.end_phase_s = stop.initial_phase_s + duration / 2;
    return true;
  }
  // The steering section itself ends at rest. Stop there even if the phase clock
  // has not reached zero. Never read a velocity from the following motion.
  ReferenceJet end{};
  if (!evaluate_trajectory(path, stop.end_phase_s, end)) {return false;}
  for (const auto & m : end.modules) {
    if (std::abs(m.angle_d1) > 1e-12 || std::abs(m.angle_d2) > 1e-12) {return false;}
  }
  double lo = 0, hi = duration;
  for (unsigned i = 0; i < 40; ++i) {
    const double mid = (lo + hi) / 2;
    const auto phase = evaluate_stop(stop.steering, mid);
    if (!phase) {return false;}
    if (phase->position_s < stop.end_phase_s) {lo = mid;} else {hi = mid;}
  }
  stop.duration_s = hi;
  return true;
}
}  // namespace

std::optional<PathStop> begin_path_stop(
  const Trajectory & path, double s, const Limits & limits) noexcept
{
  std::size_t index{};
  ReferenceJet jet{};
  if (!trajectory_segment_index(path, s, index) || !evaluate_trajectory(path, s, jet) ||
    !track_admitted(path.remaining[index], braking_limits(limits))) {return std::nullopt;}
  const auto & ref = path.segments[index];
  PathStop stop{};
  stop.initial_phase_s = stop.end_phase_s = s;
  if (ref.wheel_charts[0].steering_only) {
    bool moving = false;
    for (const auto & m : jet.modules) {moving |= m.angle_d1 != 0 || m.angle_d2 != 0;}
    if (moving && !steer_stop(path, index, limits, stop)) {return std::nullopt;}
    return stop;
  }
  const double r = ref.rotation_radius_m;
  const double v = norm(jet.velocity, r);
  if (v == 0) {
    if (jet.velocity != BodyVector{} || jet.velocity_d1 != BodyVector{}) {return std::nullopt;}
    for (const auto & m : jet.modules) {
      if (m.angle_d1 != 0 || m.angle_d2 != 0) {return std::nullopt;}
    }
    return stop;
  }
  if (!(r > 0)) {return std::nullopt;}
  const double a = dot(jet.velocity, jet.velocity_d1, r) / v;
  // A smaller cap can require more geometry. Check each candidate independently.
  for (double scale : {1., .875, .75, .625, .5, .375, .25, .125}) {
    const double j = scale * limits.braking_jerk;
    Ramp end{};
    if (!brake(stop, v, a, scale * limits.linear_deceleration, j, end)) {continue;}
    const Demand demand{v + (a > 0 ? a * a / (2 * j) : 0),
      std::max(std::abs(a), std::abs(stop.ramps[1].acceleration)), j};
    if (cover(path, index, limits, demand, end.distance, stop)) {return stop;}
  }
  return std::nullopt;
}

namespace
{
bool motion_phase(const Trajectory & path, const PathStop & stop, double t, Phase & phase) noexcept
{
  const auto & ramps = stop.ramps;
  const auto & ramp = t < ramps[1].start_s ? ramps[0] : (t < ramps[2].start_s ? ramps[1] : ramps[2]);
  const auto state = advance(ramp, t - ramp.start_s);
  std::size_t i = 0;
  for (; i + 1 < stop.count && state.distance >= stop.spans[i + 1].distance; ++i) {}
  const auto & span = stop.spans[i];
  const auto & ref = path.segments[span.segment];
  double local{};
  if (!invert(ref, span, state.distance - span.distance, local)) {return false;}
  const double base = span.segment ? path.segment_end_s[span.segment - 1] : 0.;
  const double s = std::min(base + local, stop.end_phase_s);
  ReferenceJet jet{};
  if (!evaluate_trajectory(path, s, jet)) {return false;}
  const double r = ref.rotation_radius_m;
  const double u = norm(jet.velocity, r);
  if (!(u > 0)) {return false;}
  const double du = dot(jet.velocity, jet.velocity_d1, r) / u;
  const double ddu = (dot(jet.velocity_d1, jet.velocity_d1, r) +
    dot(jet.velocity, jet.velocity_d2, r) - du * du) / u;
  const double rate_s = t == 0 ? 1 : std::max(0., state.speed) / u;
  const double accel_s = t == 0 ? 0 : (state.acceleration - du * rate_s * rate_s) / u;
  phase = {s, rate_s, accel_s,
    (state.jerk - ddu * rate_s * rate_s * rate_s - 3 * du * rate_s * accel_s) / u};
  return true;
}
}  // namespace

bool sample_path_stop(const Trajectory & path, const PathStop & stop, double elapsed,
  const Limits & limits, Sample & output, Phase & phase) noexcept
{
  if (!std::isfinite(elapsed) || elapsed < 0 || stop.count > path.count) {return false;}
  Phase next{stop.end_phase_s, 0., 0., 0.};
  if (elapsed < stop.duration_s) {
    if (stop.count > 0) {
      if (!motion_phase(path, stop, elapsed, next)) {return false;}
    } else {
      const auto value = evaluate_stop(stop.steering, elapsed);
      if (!value) {return false;}
      if (value->position_s < stop.end_phase_s) {next = *value;}
    }
  }
  Sample sample{};
  if (!sample_trajectory(path, next, sample)) {return false;}
  const double r = path.segments[0].rotation_radius_m;
  const auto within = [](double x, double limit) {return std::abs(x) <= limit * (1 + 1e-9) + 1e-12;};
  if (!within(norm(sample.acceleration, r), limits.linear_deceleration) ||
    !within(norm(sample.jerk, r), limits.braking_jerk) ||
    !within(std::hypot(sample.velocity[0], sample.velocity[1]), limits.linear_speed) ||
    !within(sample.velocity[2], limits.angular_speed) ||
    !within(std::hypot(sample.velocity[0], sample.velocity[1]) * sample.velocity[2],
    limits.centripetal_acceleration)) {return false;}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & m = limits.modules[i];
    const auto & p = path.segments[0].geometry.locations[i];
    const double wheel_jerk = std::cos(sample.steering_angle[i]) * (sample.jerk[0] - p.y * sample.jerk[2]) +
      std::sin(sample.steering_angle[i]) * (sample.jerk[1] + p.x * sample.jerk[2]) +
      sample.wheel_speed[i] * sample.steering_rate[i] * sample.steering_rate[i];
    if (!within(sample.steering_rate[i], m.steering_speed) ||
      !within(sample.steering_acceleration[i], m.steering_braking_acceleration) ||
      !within(sample.steering_jerk[i], m.steering_braking_jerk) ||
      !within(sample.wheel_speed[i], m.wheel_speed) ||
      !within(sample.wheel_acceleration[i], m.wheel_acceleration) ||
      !within(wheel_jerk, limits.braking_jerk)) {return false;}
  }
  output = sample;
  phase = next;
  return true;
}
}  // namespace ctrl_swerve::coordinated
