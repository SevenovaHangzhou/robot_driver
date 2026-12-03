#include "ctrl_swerve/twist_governor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ctrl_swerve::coordinated
{
namespace
{
bool positive(double value) noexcept {return std::isfinite(value) && value > 0.0;}

bool finite_body(const BodyVector & value) noexcept
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

bool zero_body(const BodyVector & value) noexcept
{
  return value[0] == 0.0 && value[1] == 0.0 && value[2] == 0.0;
}

bool valid_options(const GovernorOptions & o) noexcept
{
  return positive(o.minimum_transition_s) && positive(o.maximum_transition_s) &&
         o.minimum_transition_s < o.maximum_transition_s && o.ladder_rungs >= 2U &&
         o.ladder_rungs <= 64U && o.bisection_steps <= 64U && positive(o.maximum_stop_s) &&
         positive(o.minimum_limit_scale) && o.minimum_limit_scale < 1.0 &&
         std::isfinite(o.branch_hysteresis_rad) && o.branch_hysteresis_rad >= 0.0;
}

// The strictest steering capability over all modules drives one synchronized shape.
bool common_steering_limits(const Limits & limits, double & speed, double & acceleration,
  double & jerk) noexcept
{
  speed = acceleration = jerk = std::numeric_limits<double>::infinity();
  for (const auto & module : limits.modules) {
    if (!positive(module.steering_speed) || !positive(module.steering_acceleration) ||
      !positive(module.steering_jerk))
    {
      return false;
    }
    speed = std::min(speed, module.steering_speed);
    acceleration = std::min(acceleration, module.steering_acceleration);
    jerk = std::min(jerk, module.steering_jerk);
  }
  return true;
}
}  // namespace

bool restart_heading(const SteeringAngleLimits & limit, double current, double tx, double ty,
  double hysteresis, double & chosen) noexcept
{
  const double lower = limit.minimum_rad + limit.margin_rad;
  const double upper = limit.maximum_rad - limit.margin_rad;
  if (!std::isfinite(lower) || !std::isfinite(upper) || !std::isfinite(current) ||
    !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(hysteresis) || hysteresis < 0.0)
  {
    return false;
  }
  if (tx == 0.0 && ty == 0.0) {
    chosen = current;  // stationary wheel (ICR): any heading is coherent, so do not move it
    return true;
  }
  const double base = std::atan2(ty, tx);
  bool found = false;
  double best_distance = 0.0;
  double best_clearance = 0.0;
  const long first = static_cast<long>(std::ceil((lower - base) / kPi));
  const long last = static_cast<long>(std::floor((upper - base) / kPi));
  for (long k = first; k <= last; ++k) {
    const double candidate = base + static_cast<double>(k) * kPi;
    if (candidate < lower || candidate > upper) {continue;}
    const double distance = std::abs(candidate - current);
    const double clearance = std::min(candidate - lower, upper - candidate);
    if (!found || distance < best_distance - hysteresis ||
      (distance <= best_distance + hysteresis && clearance > best_clearance))
    {
      found = true;
      chosen = candidate;
      best_distance = distance;
      best_clearance = clearance;
    }
  }
  return found;
}

namespace
{
Seed rest_seed(const std::array<double, kSwerveModuleCount> & angles) noexcept
{
  Seed seed{};
  seed.steering_angle = angles;
  return seed;
}

using Segments = std::array<Reference, kMaximumTrajectorySegments>;

// Appends the constant-target hold that carries the stopping reserve and assembles the chain.
// The emergency stop from anywhere in the transition must fit maximum_stop_s; a stop from the
// hold itself only bounds the hold (see Trajectory::remaining) and is much shorter.
bool finish_motion(const Geometry & geometry, const Limits & limits,
  const GovernorOptions & options, Segments & segments, std::size_t count,
  Trajectory & output) noexcept
{
  if (count == 0U || count >= kMaximumTrajectorySegments) {return false;}
  Trajectory transition;
  double transition_s = 0.0;
  for (std::size_t i = 0; i < count; ++i) {transition_s += segments[i].duration_s;}
  if (!assemble_trajectory(segments.data(), count, transition_s, transition)) {return false;}
  const auto stopping = conservative_stop_duration(transition.envelope, limits);
  if (!stopping || !std::isfinite(*stopping) || *stopping > options.maximum_stop_s) {
    return false;
  }
  ReferenceJet terminal{};
  const auto & last = segments[count - 1U];
  if (!evaluate_reference(last, last.duration_s, terminal)) {return false;}
  PolynomialSegment hold{};
  hold.duration_s = std::max(std::nextafter(*stopping * 0.5, 1.0e300), 0.1);
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    hold.velocity_coefficients[axis][0] = terminal.velocity[axis];
  }
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    hold.steering_angle[i] = terminal.modules[i].angle;
  }
  if (admit_polynomial_reference(geometry, hold, limits, segments[count]) != BuildStatus::ready) {
    return false;
  }
  return assemble_trajectory(segments.data(), count + 1U, transition_s, output);
}

// One quintic candidate: the cheap sampled test first, then interval certification, then the
// bounded emergency stop. The generated reference keeps only its transition; the hold is
// appended explicitly so cruising stops can use the exact hold bounds.
bool quintic_motion(const Geometry & geometry, const Seed & seed, const BodyVector & target,
  double duration, const Limits & track, const Limits & limits,
  const GovernorOptions & options, Trajectory & output) noexcept
{
  if (!sampled_admissible(geometry, seed, target, duration, track)) {return false;}
  auto built = generate_common_reference(geometry, seed, target, duration, track);
  if (built.status != BuildStatus::ready || !built.reference) {return false;}
  Segments segments{};
  segments[0] = *built.reference;
  segments[0].duration_s = segments[0].transition_s;
  return finish_motion(geometry, limits, options, segments, 1U, output);
}

// A2 for transitions that change wheel headings or start accelerating: bounded minimum-
// duration search over the admitted quintic family. Admission is not assumed monotone in
// duration, so the ladder finds the first admitted rung and bisection only refines inside
// that bracket. Deterministic for identical inputs.
bool quintic_search(const Geometry & geometry, const Seed & seed, const BodyVector & target,
  const Limits & track, const Limits & limits, const GovernorOptions & options,
  Trajectory & output, DurationSearch & search) noexcept
{
  const double ratio = options.maximum_transition_s / options.minimum_transition_s;
  double rejected = 0.0;
  for (std::size_t rung = 0; rung < options.ladder_rungs; ++rung) {
    const double duration = options.minimum_transition_s * std::pow(
      ratio, static_cast<double>(rung) / static_cast<double>(options.ladder_rungs - 1U));
    Trajectory candidate;
    if (!quintic_motion(geometry, seed, target, duration, track, limits, options, candidate)) {
      rejected = duration;
      continue;
    }
    output = candidate;
    double admitted = duration;
    if (rejected > 0.0) {
      for (std::size_t step = 0; step < options.bisection_steps; ++step) {
        const double middle = 0.5 * (rejected + admitted);
        if (quintic_motion(geometry, seed, target, middle, track, limits, options, candidate)) {
          admitted = middle;
          output = candidate;
        } else {
          rejected = middle;
        }
      }
    }
    search = {admitted, rejected};
    return true;
  }
  return false;
}

// One S-curve candidate at a fraction of the limit-derived peak acceleration and jerk. The
// common fraction sigma goes 0 -> 1 along the straight line from seed to target velocity with
// three constant-jerk phases; velocity is quadratic in each phase.
bool scurve_motion(const Geometry & geometry, const Seed & seed, const BodyVector & target,
  double acceleration, double jerk, const Limits & track, const Limits & limits,
  const GovernorOptions & options, Trajectory & output, double & transition_s) noexcept
{
  double tj = 0.0, ta = 0.0;
  if (acceleration * acceleration / jerk >= 1.0) {
    tj = std::sqrt(1.0 / jerk);
  } else {
    tj = acceleration / jerk;
    ta = 1.0 / acceleration - tj;
  }
  const std::array<double, 3> durations{tj, ta, tj};
  const std::array<double, 3> jerks{jerk, 0.0, -jerk};
  BodyVector change{};
  for (std::size_t axis = 0; axis < 3U; ++axis) {change[axis] = target[axis] - seed.velocity[axis];}
  Segments segments{};
  std::size_t count = 0U;
  double sigma = 0.0, rate = 0.0;
  transition_s = 0.0;
  for (std::size_t k = 0; k < 3U; ++k) {
    const double t = durations[k];
    if (!(t > 0.0)) {continue;}
    PolynomialSegment segment{};
    segment.duration_s = t;
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      auto & c = segment.velocity_coefficients[axis];
      c[0] = seed.velocity[axis] + sigma * change[axis];
      c[1] = rate * t * change[axis];
      c[2] = 0.5 * jerks[k] * t * t * change[axis];
    }
    // Every wheel keeps its heading: the seed state and the target lie on one wheel line.
    segment.steering_angle = seed.steering_angle;
    if (admit_polynomial_reference(geometry, segment, track, segments[count]) != BuildStatus::ready) {
      return false;
    }
    ++count;
    sigma += rate * t + 0.5 * jerks[k] * t * t;
    rate += jerks[k] * t;
    transition_s += t;
  }
  return finish_motion(geometry, limits, options, segments, count, output);
}

// Time-optimal S-curve when the transition keeps every wheel heading (a start from rest
// after synchronized steering, or a speed change or stop along the same instantaneous
// centre) and starts without acceleration. The limit fraction is searched like A2 so the
// certified stop reserve stays within maximum_stop_s.
bool scurve_search(const Geometry & geometry, const Seed & seed, const BodyVector & target,
  const Limits & track, const Limits & limits, const GovernorOptions & options,
  Trajectory & output, DurationSearch & search) noexcept
{
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    if (seed.steering_rate[i] != 0.0 || seed.steering_acceleration[i] != 0.0) {return false;}
  }
  if (!zero_body(seed.acceleration)) {return false;}
  BodyVector change{};
  for (std::size_t axis = 0; axis < 3U; ++axis) {change[axis] = target[axis] - seed.velocity[axis];}
  const double planar = std::hypot(change[0], change[1]);
  const double yaw = std::abs(change[2]);
  double radius = 0.0;
  double acceleration = std::numeric_limits<double>::infinity();
  if (planar > 0.0) {acceleration = std::min(acceleration, track.linear_acceleration / planar);}
  if (yaw > 0.0) {acceleration = std::min(acceleration, track.angular_acceleration / yaw);}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & p = geometry.locations[i];
    radius = std::max(radius, std::hypot(p.x, p.y));
    const double wheel = std::hypot(change[0] - change[2] * p.y, change[1] + change[2] * p.x);
    if (wheel > 0.0) {
      acceleration = std::min(acceleration, track.modules[i].wheel_acceleration / wheel);
    }
  }
  const double equivalent = std::hypot(planar, radius * yaw);
  if (!positive(acceleration) || !positive(equivalent)) {return false;}
  const double jerk = track.equivalent_jerk / equivalent;
  // The stop law needs headroom above the transition's own acceleration and jerk. Two
  // deterministic passes back off either the jerk alone (full acceleration) or both together;
  // the faster admitted transition wins (a pure spin, for example, needs angular headroom,
  // which only the second pass gives). Each pass: ladder from 1 down to minimum_limit_scale,
  // then bisection toward the larger admitted scale.
  bool found = false;
  double best_s = std::numeric_limits<double>::infinity();
  for (const bool scale_acceleration : {false, true}) {
    const auto attempt = [&](double scale, Trajectory & candidate, double & candidate_s) {
      return scurve_motion(geometry, seed, target,
        scale_acceleration ? scale * acceleration : acceleration, scale * jerk, track,
        limits, options, candidate, candidate_s);
    };
    double rejected = 0.0;
    double rejected_s = 0.0;
    for (std::size_t rung = 0; rung < options.ladder_rungs; ++rung) {
      const double scale = std::pow(options.minimum_limit_scale,
        static_cast<double>(rung) / static_cast<double>(options.ladder_rungs - 1U));
      Trajectory candidate;
      double candidate_s = 0.0;
      if (!attempt(scale, candidate, candidate_s)) {
        rejected = scale;
        rejected_s = candidate_s;
        continue;
      }
      double admitted = scale;
      double admitted_s = candidate_s;
      Trajectory best_candidate = candidate;
      if (rejected > 0.0) {
        for (std::size_t step = 0; step < options.bisection_steps; ++step) {
          const double middle = 0.5 * (rejected + admitted);
          if (attempt(middle, candidate, candidate_s)) {
            admitted = middle;
            admitted_s = candidate_s;
            best_candidate = candidate;
          } else {
            rejected = middle;
            rejected_s = candidate_s;
          }
        }
      }
      if (admitted_s < best_s) {
        best_s = admitted_s;
        output = best_candidate;
        search = {admitted_s, rejected_s};
        found = true;
      }
      break;
    }
  }
  return found;
}

// A transition that lowers the planar speed is braking: it may use linear_deceleration. Its
// jerk stays at equivalent_jerk so the stop law keeps its braking_jerk headroom.
// The S-curve is preferred; the quintic family covers heading changes and moving seeds.
bool shortest_motion(const Geometry & geometry, const Seed & seed, const BodyVector & target,
  const Limits & limits, const GovernorOptions & options, Trajectory & output,
  DurationSearch & search) noexcept
{
  const bool braking = std::hypot(target[0], target[1]) <
    std::hypot(seed.velocity[0], seed.velocity[1]);
  Limits track = limits;
  if (braking) {track.linear_acceleration = limits.linear_deceleration;}
  return scurve_search(geometry, seed, target, track, limits, options, output, search) ||
         quintic_search(geometry, seed, target, track, limits, options, output, search);
}

bool stationary(const Sample & s) noexcept
{
  if (!zero_body(s.velocity) || !zero_body(s.acceleration)) {return false;}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    if (s.wheel_speed[i] != 0.0 || s.steering_rate[i] != 0.0 ||
      s.steering_acceleration[i] != 0.0)
    {
      return false;
    }
  }
  return true;
}

// The steering S-curve as STEER segments: one cubic-in-u polynomial per non-empty phase and
// module, theta_i = from_i + ratio_i * p(t). This is exactly what the trajectory interface
// carries, so the driver admits the same geometry the governor samples.
std::size_t steering_segments(const SteeringShape & shape,
  const std::array<double, kSwerveModuleCount> & from,
  const std::array<double, kSwerveModuleCount> & ratio,
  std::array<PolynomialSegment, 7> & output) noexcept
{
  std::size_t count = 0U;
  for (std::size_t k = 0; k < 7U; ++k) {
    const double t = shape.duration_s[k];
    if (!(t > 0.0)) {continue;}
    PolynomialSegment segment{};
    segment.kind = PolynomialSegment::Kind::steer;
    segment.duration_s = t;
    const double p = shape.start_position[k];
    const double v = shape.start_velocity[k];
    const double a = shape.start_acceleration[k];
    const double j = shape.jerk[k];
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      const double r = ratio[i];
      segment.steering_coefficients[i] = {
        from[i] + r * p, r * v * t, 0.5 * r * a * t * t, r * j * t * t * t / 6.0, 0.0, 0.0};
      segment.steering_angle[i] = from[i] + r * p;
      segment.steering_rate[i] = r * v;
      segment.steering_acceleration[i] = r * a;
    }
    output[count++] = segment;
  }
  return count;
}

// One steering candidate: every STEER segment must pass driver admission and the stop law
// over the steering envelope must fit maximum_stop_s (a stop during steering slows the
// common steering phase to rest; the wheels never roll).
bool admitted_steering(const Geometry & geometry, const Limits & limits,
  const GovernorOptions & options, double distance, double speed, double acceleration,
  double jerk, const std::array<double, kSwerveModuleCount> & from,
  const std::array<double, kSwerveModuleCount> & ratio, SteeringShape & output) noexcept
{
  SteeringShape shape;
  if (!build_steering_shape(distance, speed, acceleration, jerk, shape)) {return false;}
  std::array<PolynomialSegment, 7> polynomials{};
  const std::size_t count = steering_segments(shape, from, ratio, polynomials);
  Segments segments{};
  for (std::size_t k = 0; k < count; ++k) {
    if (admit_polynomial_reference(geometry, polynomials[k], limits, segments[k]) !=
      BuildStatus::ready)
    {
      return false;
    }
  }
  Trajectory steering;
  if (count == 0U || !assemble_trajectory(segments.data(), count, 0.0, steering)) {return false;}
  const auto stopping = conservative_stop_duration(steering.envelope, limits);
  if (!stopping || *stopping > options.maximum_stop_s) {return false;}
  output = shape;
  return true;
}

// Synchronized steering at the largest fraction of the steering acceleration and jerk that
// leaves the stop law headroom (same ladder-plus-bisection as A2).
bool certified_steering(const Geometry & geometry, const Limits & limits,
  const GovernorOptions & options, double distance,
  const std::array<double, kSwerveModuleCount> & from,
  const std::array<double, kSwerveModuleCount> & ratio, SteeringShape & output) noexcept
{
  double speed = 0.0, acceleration = 0.0, jerk = 0.0;
  if (!common_steering_limits(limits, speed, acceleration, jerk)) {return false;}
  // A shape that cruises exactly at a limit is rejected by the interval enclosure's outward
  // rounding, so all three stay 1e-4 inside (as for targets in feasible_target).
  constexpr double inside = 1.0 - 1e-4;
  speed *= inside;
  acceleration *= inside;
  jerk *= inside;
  // The steering S-curve's exact envelope is known in closed form (peak rate, the scaled
  // acceleration and jerk, times each module's ratio), so the stop-law fit is searched on it
  // without interval arithmetic. Interval certification then runs once on the result and
  // only steps down if its enclosure is slightly wider than the closed form.
  const auto fits = [&](double scale) {
    SteeringShape shape;
    if (!build_steering_shape(distance, speed, scale * acceleration, scale * jerk, shape)) {
      return false;
    }
    double peak = 0.0;
    for (double v : shape.start_velocity) {peak = std::max(peak, std::abs(v));}
    ReferenceBounds envelope{};
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      const double r = std::abs(ratio[i]);
      const double to = from[i] + ratio[i] * distance;
      envelope.modules[i].minimum_angle = std::min(from[i], to);
      envelope.modules[i].maximum_angle = std::max(from[i], to);
      envelope.modules[i].steering_derivatives = {r * peak, r * scale * acceleration,
        r * scale * jerk};
    }
    const auto stopping = conservative_stop_duration(envelope, limits);
    return stopping && *stopping <= options.maximum_stop_s;
  };
  double admitted = 0.0;
  double rejected = 0.0;
  for (std::size_t rung = 0; rung < options.ladder_rungs; ++rung) {
    const double scale = std::pow(options.minimum_limit_scale,
      static_cast<double>(rung) / static_cast<double>(options.ladder_rungs - 1U));
    if (fits(scale)) {
      admitted = scale;
      break;
    }
    rejected = scale;
  }
  if (!(admitted > 0.0)) {return false;}
  if (rejected > 0.0) {
    for (int step = 0; step < 30; ++step) {
      const double middle = 0.5 * (rejected + admitted);
      (fits(middle) ? admitted : rejected) = middle;
    }
  }
  for (int attempt = 0; attempt < 8; ++attempt) {
    const double scale = admitted * std::pow(0.97, attempt);
    if (admitted_steering(geometry, limits, options, distance, speed, scale * acceleration,
      scale * jerk, from, ratio, output))
    {
      return true;
    }
  }
  return false;
}

// Steering and restart from known rest angles. Shared by plan_from_rest and stop-steer-restart.
TransitionStatus steer_and_restart(const Geometry & geometry, const Limits & limits,
  const std::array<double, kSwerveModuleCount> & angles, const BodyVector & target,
  const GovernorOptions & options, TransitionPlan & plan) noexcept
{
  plan.steer_from = angles;
  plan.steer_ratio = {};
  plan.steer = {};
  plan.has_steer = false;
  plan.has_motion = !zero_body(target);
  if (!plan.has_motion) {
    // Rest target: holding the current angles is the complete plan.
    plan.time_to_target_s = 0.0;
    return TransitionStatus::ready;
  }
  std::array<double, kSwerveModuleCount> goal{};
  double longest = 0.0;
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & p = geometry.locations[i];
    const double tx = target[0] - target[2] * p.y;
    const double ty = target[1] + target[2] * p.x;
    if (!restart_heading(geometry.steering[i], angles[i], tx, ty,
      options.branch_hysteresis_rad, goal[i]))
    {
      return TransitionStatus::infeasible;
    }
    longest = std::max(longest, std::abs(goal[i] - angles[i]));
  }
  plan.has_steer = longest > 0.0;
  if (plan.has_steer) {
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      plan.steer_ratio[i] = (goal[i] - angles[i]) / longest;
    }
    if (!certified_steering(geometry, limits, options, longest, angles, plan.steer_ratio,
      plan.steer))
    {
      return TransitionStatus::infeasible;
    }
  }
  if (!shortest_motion(geometry, rest_seed(goal), target, limits, options, plan.motion,
    plan.search))
  {
    return TransitionStatus::infeasible;
  }
  plan.time_to_target_s = plan.steer.total_s + plan.motion.track_end_s;
  return TransitionStatus::ready;
}

void sample_rest(const std::array<double, kSwerveModuleCount> & angles, Sample & out) noexcept
{
  out = Sample{};
  out.steering_angle = angles;
}
}  // namespace

bool build_steering_shape(double distance_rad, double speed, double acceleration, double jerk,
  SteeringShape & output) noexcept
{
  if (!std::isfinite(distance_rad) || distance_rad < 0.0 || !positive(speed) ||
    !positive(acceleration) || !positive(jerk))
  {
    return false;
  }
  SteeringShape shape{};
  shape.distance_rad = distance_rad;
  if (distance_rad == 0.0) {
    output = shape;
    return true;
  }
  const auto phases = [&](double v, double & tj, double & ta) {
    if (v <= acceleration * acceleration / jerk) {
      tj = std::sqrt(v / jerk);
      ta = 0.0;
    } else {
      tj = acceleration / jerk;
      ta = v / acceleration - tj;
    }
    return v * (2.0 * tj + ta);  // distance spent accelerating plus decelerating
  };
  double tj = 0.0, ta = 0.0, peak = speed;
  if (phases(speed, tj, ta) > distance_rad) {
    double low = 0.0, high = speed;
    for (int i = 0; i < 200; ++i) {
      const double middle = 0.5 * (low + high);
      double a = 0.0, b = 0.0;
      (phases(middle, a, b) < distance_rad ? low : high) = middle;
    }
    peak = low;
    phases(peak, tj, ta);
  }
  if (!positive(peak) || !positive(tj)) {return false;}
  const double cruise = std::max(0.0, (distance_rad - peak * (2.0 * tj + ta)) / peak);
  shape.duration_s = {tj, ta, tj, cruise, tj, ta, tj};
  shape.jerk = {jerk, 0.0, -jerk, 0.0, -jerk, 0.0, jerk};
  double p = 0.0, v = 0.0, a = 0.0;
  for (std::size_t k = 0; k < 7U; ++k) {
    shape.start_position[k] = p;
    shape.start_velocity[k] = v;
    shape.start_acceleration[k] = a;
    const double t = shape.duration_s[k], j = shape.jerk[k];
    p += v * t + a * t * t / 2.0 + j * t * t * t / 6.0;
    v += a * t + j * t * t / 2.0;
    a += j * t;
    shape.total_s += t;
  }
  if (!std::isfinite(shape.total_s) || !std::isfinite(p)) {return false;}
  output = shape;
  return true;
}

BodyVector feasible_target(
  const Geometry & geometry, const Limits & limits, const BodyVector & requested) noexcept
{
  // The interval enclosure overestimates a velocity that ends exactly on a bound by about
  // 1e-6 relative, so targets are kept 1e-4 inside every speed and centripetal bound.
  constexpr double inside = 1.0 - 1e-4;
  const double planar = std::hypot(requested[0], requested[1]);
  const double yaw = std::abs(requested[2]);
  double scale = 1.0;
  const double linear = inside * limits.linear_speed;
  const double angular = inside * limits.angular_speed;
  if (planar > linear) {scale = std::min(scale, linear / planar);}
  if (yaw > angular) {scale = std::min(scale, angular / yaw);}
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & p = geometry.locations[i];
    const double wheel = std::hypot(requested[0] - requested[2] * p.y,
      requested[1] + requested[2] * p.x);
    const double cap = inside * limits.modules[i].wheel_speed;
    if (wheel > cap) {scale = std::min(scale, cap / wheel);}
  }
  // Centripetal acceleration scales with the square of a uniform scale.
  const double centripetal = inside * limits.centripetal_acceleration;
  if (planar * yaw > centripetal) {
    scale = std::min(scale, std::sqrt(centripetal / (planar * yaw)));
  }
  if (scale >= 1.0) {return requested;}
  return {requested[0] * scale, requested[1] * scale, requested[2] * scale};
}

TransitionStatus plan_from_rest(const Geometry & geometry, const Limits & limits,
  const std::array<double, kSwerveModuleCount> & angles, const BodyVector & requested,
  const GovernorOptions & options, TransitionPlan & output) noexcept
{
  if (!valid_options(options) || !finite_body(requested) || !valid_limits(limits)) {
    return TransitionStatus::invalid_input;
  }
  const BodyVector target = feasible_target(geometry, limits, requested);
  for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
    const auto & limit = geometry.steering[i];
    if (!std::isfinite(angles[i]) || angles[i] < limit.minimum_rad + limit.margin_rad ||
      angles[i] > limit.maximum_rad - limit.margin_rad)
    {
      return TransitionStatus::invalid_input;
    }
  }
  TransitionPlan plan{};
  plan.strategy = TransitionStrategy::steer_restart;
  const auto status = steer_and_restart(geometry, limits, angles, target, options, plan);
  if (status == TransitionStatus::ready) {output = plan;}
  return status;
}

TransitionStatus plan_from_motion(const Geometry & geometry, const Limits & limits,
  const Trajectory & active, double phase_s, const BodyVector & requested,
  const GovernorOptions & options, TransitionPlan & output) noexcept
{
  if (!valid_options(options) || !finite_body(requested) || !valid_limits(limits) ||
    !std::isfinite(phase_s) || phase_s < 0.0 || phase_s > active.track_end_s)
  {
    return TransitionStatus::invalid_input;
  }
  const BodyVector target = feasible_target(geometry, limits, requested);
  Sample now{};
  if (!sample_trajectory(active, Phase{phase_s}, now)) {return TransitionStatus::invalid_input;}
  if (stationary(now)) {
    return plan_from_rest(geometry, limits, now.steering_angle, target, options, output);
  }

  // A1 candidate 1: direct common transition from the exact current state, if one exists.
  TransitionPlan direct{};
  Seed seed{};
  seed.velocity = now.velocity;
  seed.acceleration = now.acceleration;
  seed.jerk = now.jerk;
  seed.steering_angle = now.steering_angle;
  seed.steering_rate = now.steering_rate;
  seed.steering_acceleration = now.steering_acceleration;
  const bool direct_ready = shortest_motion(geometry, seed, target, limits, options,
    direct.motion, direct.search);
  if (direct_ready) {
    direct.strategy = TransitionStrategy::direct;
    direct.has_motion = true;
    direct.time_to_target_s = direct.motion.track_end_s;
  }

  // A1 candidate 2: common-phase stop on the active geometry, then steering and restart.
  // The restart search is skipped when the stop alone already takes longer than direct;
  // ties keep direct, so the choice is unchanged.
  TransitionPlan stopped{};
  bool stop_ready = false;
  const auto stopping = begin_trajectory_stop(active, phase_s, limits);
  Sample rest{};
  if (stopping.status == StopStatus::ready && stopping.stop &&
    (!direct_ready || stopping.stop->duration_s < direct.time_to_target_s) &&
    sample_trajectory_stop(active, *stopping.stop, stopping.stop->duration_s, rest))
  {
    stopped.has_stop = true;
    stopped.stopping = active;
    stopped.stop = *stopping.stop;
    stop_ready = true;
    if (zero_body(target)) {
      stopped.strategy = TransitionStrategy::stop;
      stopped.steer_from = rest.steering_angle;
      stopped.time_to_target_s = stopping.stop->duration_s;
    } else {
      stopped.strategy = TransitionStrategy::stop_steer_restart;
      stop_ready = steer_and_restart(geometry, limits, rest.steering_angle, target, options,
        stopped) == TransitionStatus::ready;
      stopped.time_to_target_s += stopping.stop->duration_s;
    }
  }
  if (!direct_ready && !stop_ready) {return TransitionStatus::infeasible;}
  output = (direct_ready && (!stop_ready || direct.time_to_target_s <= stopped.time_to_target_s)) ?
    direct : stopped;
  return TransitionStatus::ready;
}

namespace
{
struct Segment
{
  enum Kind : std::uint8_t { stopping, steering, motion, rest } kind{rest};
  double start_s{0.0};
  double end_s{0.0};  // +infinity for motion and rest
};

Segment segment_at(const TransitionPlan & plan, double t) noexcept
{
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  double start = 0.0;
  if (plan.has_stop) {
    const double end = start + plan.stop.duration_s;
    if (t < end || (!plan.has_steer && !plan.has_motion)) {
      return {t < end ? Segment::stopping : Segment::rest, t < end ? start : end,
        t < end ? end : kInfinity};
    }
    start = end;
  }
  if (plan.has_steer) {
    const double end = start + plan.steer.total_s;
    if (t < end) {return {Segment::steering, start, end};}
    start = end;
  }
  return {plan.has_motion ? Segment::motion : Segment::rest, start, kInfinity};
}
}  // namespace

double next_replan_s(const TransitionPlan & plan, double elapsed_s) noexcept
{
  const auto segment = segment_at(plan, elapsed_s);
  return segment.kind == Segment::stopping || segment.kind == Segment::steering ?
    segment.end_s : elapsed_s;
}

TransitionStatus plan_from_plan(const Geometry & geometry, const Limits & limits,
  const TransitionPlan & base, double elapsed_s, const BodyVector & target,
  const GovernorOptions & options, TransitionPlan & output) noexcept
{
  if (!std::isfinite(elapsed_s) || elapsed_s < 0.0 ||
    next_replan_s(base, elapsed_s) != elapsed_s)
  {
    return TransitionStatus::invalid_input;
  }
  Sample now{};
  if (!sample_plan(base, elapsed_s, now)) {return TransitionStatus::invalid_input;}
  if (stationary(now)) {
    return plan_from_rest(geometry, limits, now.steering_angle, target, options, output);
  }
  const auto segment = segment_at(base, elapsed_s);
  if (segment.kind != Segment::motion) {return TransitionStatus::invalid_input;}
  return plan_from_motion(geometry, limits, base.motion,
    std::min(elapsed_s - segment.start_s, base.motion.track_end_s), target, options, output);
}

bool begin_plan_stop(
  const TransitionPlan & plan, double elapsed_s, const Limits & limits, PlanStop & output) noexcept
{
  if (!std::isfinite(elapsed_s) || elapsed_s < 0.0) {return false;}
  const auto segment = segment_at(plan, elapsed_s);
  PlanStop result{};
  result.started_s = elapsed_s;
  if (segment.kind == Segment::motion) {
    const double phase = std::min(elapsed_s - segment.start_s, plan.motion.track_end_s);
    const auto stopping = begin_trajectory_stop(plan.motion, phase, limits);
    if (!stopping.stop) {return false;}
    result.braking = true;
    result.stop = *stopping.stop;
    result.duration_s = stopping.stop->duration_s;
  } else {
    result.segment_end_s = segment.kind == Segment::rest ? elapsed_s : segment.end_s;
    result.duration_s = result.segment_end_s - elapsed_s;
  }
  output = result;
  return true;
}

bool sample_plan_stop(
  const TransitionPlan & plan, const PlanStop & stop, double since_s, Sample & output) noexcept
{
  if (!std::isfinite(since_s) || since_s < 0.0) {return false;}
  if (stop.braking) {
    return sample_trajectory_stop(
      plan.motion, stop.stop, std::min(since_s, stop.stop.duration_s), output);
  }
  // At a segment end the next segment starts from the same rest state.
  return sample_plan(plan, std::min(stop.started_s + since_s, stop.segment_end_s), output);
}

bool sample_plan(const TransitionPlan & plan, double elapsed_s, Sample & output) noexcept
{
  if (!std::isfinite(elapsed_s) || elapsed_s < 0.0) {return false;}
  double t = elapsed_s;
  if (plan.has_stop) {
    if (t < plan.stop.duration_s || (!plan.has_steer && !plan.has_motion)) {
      return sample_trajectory_stop(
        plan.stopping, plan.stop, std::min(t, plan.stop.duration_s), output);
    }
    t -= plan.stop.duration_s;
  }
  if (plan.has_steer) {
    if (t < plan.steer.total_s || !plan.has_motion) {
      const auto & s = plan.steer;
      Sample result{};
      double p = s.distance_rad, v = 0.0, a = 0.0, j = 0.0;
      double start = 0.0;
      for (std::size_t k = 0; k < 7U; ++k) {
        if (t < start + s.duration_s[k]) {
          const double d = t - start;
          j = s.jerk[k];
          p = s.start_position[k] + s.start_velocity[k] * d +
            s.start_acceleration[k] * d * d / 2.0 + j * d * d * d / 6.0;
          v = s.start_velocity[k] + s.start_acceleration[k] * d + j * d * d / 2.0;
          a = s.start_acceleration[k] + j * d;
          break;
        }
        start += s.duration_s[k];
      }
      p = std::clamp(p, 0.0, s.distance_rad);
      for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
        const double r = plan.steer_ratio[i];
        result.steering_angle[i] = plan.steer_from[i] + r * p;
        result.steering_rate[i] = r * v;
        result.steering_acceleration[i] = r * a;
        result.steering_jerk[i] = r * j;
      }
      output = result;
      return true;
    }
    t -= plan.steer.total_s;
  }
  if (plan.has_motion) {
    return sample_trajectory(plan.motion, Phase{std::min(t, plan.motion.track_end_s)}, output);
  }
  sample_rest(plan.steer_from, output);
  return true;
}

bool export_request(const Geometry & geometry, const Limits & limits,
  const TransitionPlan & plan, double cruise_s, TrajectoryRequest & output) noexcept
{
  if (plan.has_stop || !plan.has_motion || plan.motion.count == 0U ||
    !std::isfinite(cruise_s) || cruise_s < 0.0)
  {
    return false;
  }
  TrajectoryRequest request{};
  double track_end = 0.0;
  if (plan.has_steer) {
    std::array<PolynomialSegment, 7> steering{};
    const std::size_t count = steering_segments(plan.steer, plan.steer_from, plan.steer_ratio,
      steering);
    for (std::size_t k = 0; k < count; ++k) {
      request.segments[request.count++] = steering[k];
      track_end += steering[k].duration_s;
    }
  }
  if (request.count + plan.motion.count > kMaximumTrajectorySegments) {return false;}
  for (std::size_t k = 0; k < plan.motion.count; ++k) {
    const auto & reference = plan.motion.segments[k];
    ReferenceJet initial{};
    if (!evaluate_reference(reference, 0.0, initial)) {return false;}
    auto & segment = request.segments[request.count++];
    segment.duration_s = reference.duration_s;
    segment.velocity_coefficients = reference.velocity_coefficients;
    for (std::size_t i = 0; i < kSwerveModuleCount; ++i) {
      segment.steering_angle[i] = initial.modules[i].angle;
      segment.steering_rate[i] = initial.modules[i].angle_d1;
      segment.steering_acceleration[i] = initial.modules[i].angle_d2;
    }
  }
  track_end += plan.motion.track_end_s + cruise_s;
  request.track_end_s = track_end;
  request.segments[request.count - 1U].duration_s += cruise_s;
  // The driver admits against the whole request's envelope, steering included, so the hold
  // must cover that stop law, not just the motion's own.
  Segments admitted{};
  for (std::size_t k = 0; k < request.count; ++k) {
    if (admit_polynomial_reference(geometry, request.segments[k], limits, admitted[k]) !=
      BuildStatus::ready)
    {
      return false;
    }
  }
  Trajectory whole;
  if (!assemble_trajectory(admitted.data(), request.count, track_end, whole)) {return false;}
  const auto stopping = conservative_stop_duration(whole.envelope, limits);
  if (!stopping || !std::isfinite(*stopping)) {return false;}
  auto & hold = request.segments[request.count - 1U];
  const double reserve = whole.duration_s - track_end;
  if (*stopping * 0.5 > reserve) {
    hold.duration_s += std::nextafter(*stopping * 0.5 - reserve, 1.0e300) * (1.0 + 1e-9);
  }
  output = request;
  return true;
}
}  // namespace ctrl_swerve::coordinated
