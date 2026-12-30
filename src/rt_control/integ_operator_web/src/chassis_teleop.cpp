#include "chassis_teleop.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <new>

#include "ctrl_swerve/path_stop.hpp"
#include "ctrl_swerve/twist_governor.hpp"

namespace cs = ctrl_swerve::coordinated;

struct TeleopPlanner
{
  // The complete intended motion. Its last segment holds the target twist and may be extended.
  struct Plan
  {
    cs::TrajectoryRequest request{};
    cs::Trajectory admitted{};
    cs::BodyVector target{};
  };
  cs::Geometry geometry{};
  cs::Limits limits{};
  cs::GovernorOptions options{};
  Plan committed{}, candidate{};
  // The candidate continues the committed plan (renewal) and only moves its time origin.
  bool renewal{false};
  double renewal_at_s{0.0};
  double origin_s{0.0};  // start of the last installed window on the committed plan's own time
  bool have_plan{false}, have_candidate{false};
};

namespace
{
constexpr double kSliver = 0.005;
// Largest change, relative to the committed target, that may wait for the next cycle.
constexpr double kSmallChange = 0.35;
constexpr double kSameTarget = 1e-3;

double planar(const cs::BodyVector & v) noexcept
{
  return std::hypot(v[0], v[1]);
}

bool within(const cs::BodyVector & a, const cs::BodyVector & b, double ratio, double absolute)
{
  return std::hypot(a[0] - b[0], a[1] - b[1]) <= ratio * planar(b) + absolute &&
         std::abs(a[2] - b[2]) <= ratio * std::abs(b[2]) + absolute;
}

// Wheels are turning in place at this plan time; that part always runs to its end.
bool steering_at(const cs::TrajectoryRequest & request, double at_s) noexcept
{
  double end = 0.0;
  for (std::size_t i = 0; i < request.count; ++i) {
    end += request.segments[i].duration_s;
    if (at_s < end) {
      return request.segments[i].kind == cs::PolynomialSegment::Kind::steer;
    }
  }
  return false;
}

// The executor stops the chassis in the first cycle whose phase leaves no admitted stop. Reject such
// a plan here, before it is sent, instead of discovering it as an unexpected stop while driving.
bool stoppable(const cs::Trajectory & path, double end_s, const cs::Limits & limits) noexcept
{
  constexpr double step = 0.01;
  for (double at = 0.0; at < end_s; at += step) {
    if (!cs::begin_path_stop(path, at, limits)) {
      return false;
    }
  }
  return static_cast<bool>(cs::begin_path_stop(path, end_s, limits));
}

// Coefficients in u of p(u) re-expressed on the remainder [from, 1] of the same segment.
cs::Polynomial tail(const cs::Polynomial & p, double from) noexcept
{
  static constexpr double binomial[6][6] = {{1, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0},
                                            {1, 2, 1, 0, 0, 0}, {1, 3, 3, 1, 0, 0},
                                            {1, 4, 6, 4, 1, 0}, {1, 5, 10, 10, 5, 1}};
  cs::Polynomial out{};
  const double scale = 1.0 - from;
  for (std::size_t k = 0; k < 6U; ++k) {
    for (std::size_t j = 0; j <= k; ++j) {
      out[j] += p[k] * binomial[k][j] * std::pow(from, static_cast<double>(k - j)) *
                std::pow(scale, static_cast<double>(j));
    }
  }
  return out;
}

bool window(
  const TeleopPlanner & planner, const TeleopPlanner::Plan & plan, double from_s, double horizon_s,
  TeleopRequest & output)
{
  if (!std::isfinite(from_s) || from_s < 0.0 || !std::isfinite(horizon_s) || horizon_s <= 0.0) {
    return false;
  }
  const auto & full = plan.request;
  std::size_t index = 0U;
  double start = 0.0;
  while (index + 1U < full.count && from_s >= start + full.segments[index].duration_s) {
    start += full.segments[index++].duration_s;
  }
  cs::TrajectoryRequest request{};
  for (std::size_t i = index; i < full.count; ++i) {
    request.segments[request.count++] = full.segments[i];
  }
  const bool holding = index + 1U == full.count;
  const double local = from_s - start;
  if (!holding && local > 0.0) {
    auto & first = request.segments[0];
    const double from = local / first.duration_s;
    cs::Sample now{};
    if (from >= 1.0 || !cs::sample_trajectory(plan.admitted, cs::Phase{from_s}, now)) {
      return false;
    }
    for (auto & axis : first.velocity_coefficients) {
      axis = tail(axis, from);
    }
    for (auto & wheel : first.steering_coefficients) {
      wheel = tail(wheel, from);
    }
    first.duration_s -= local;
    first.steering_angle = now.steering_angle;
    first.steering_rate = now.steering_rate;
    first.steering_acceleration = now.steering_acceleration;
  }
  // The terminal hold is constant, so keeping it at full length plus the horizon preserves the
  // stopping reserve wherever the window ends.
  request.segments[request.count - 1U].duration_s += horizon_s;
  request.track_end_s = horizon_s;

  cs::Trajectory admitted{};
  if (
    cs::admit_trajectory(planner.geometry, request, planner.limits, admitted) !=
      cs::BuildStatus::ready ||
    !stoppable(admitted, horizon_s, planner.limits)) {
    return false;
  }
  output = {};
  output.count = static_cast<std::uint32_t>(request.count);
  output.track_end_s = request.track_end_s;
  for (std::size_t i = 0; i < request.count; ++i) {
    const auto & in = request.segments[i];
    const auto & bounds = admitted.segments[i].envelope;
    auto & out = output.segments[i];
    out.kind = static_cast<std::uint8_t>(in.kind);
    out.duration_s = in.duration_s;
    std::copy(in.velocity_coefficients[0].begin(), in.velocity_coefficients[0].end(), out.vx);
    std::copy(in.velocity_coefficients[1].begin(), in.velocity_coefficients[1].end(), out.vy);
    std::copy(in.velocity_coefficients[2].begin(), in.velocity_coefficients[2].end(), out.omega);
    std::copy(in.steering_angle.begin(), in.steering_angle.end(), out.steering_angle);
    std::copy(in.steering_rate.begin(), in.steering_rate.end(), out.steering_rate);
    std::copy(
      in.steering_acceleration.begin(), in.steering_acceleration.end(), out.steering_acceleration);
    for (std::size_t m = 0; m < 4U; ++m) {
      std::copy(
        in.steering_coefficients[m].begin(), in.steering_coefficients[m].end(),
        out.steering_coefficients + 6U * m);
      out.steering_min_angle[m] = bounds.modules[m].minimum_angle;
      out.steering_max_angle[m] = bounds.modules[m].maximum_angle;
      std::copy(
        bounds.modules[m].steering_derivatives.begin(),
        bounds.modules[m].steering_derivatives.end(), out.steering_derivative_bounds + 3U * m);
      std::copy(
        bounds.modules[m].wheel_derivatives.begin(), bounds.modules[m].wheel_derivatives.end(),
        out.wheel_derivative_bounds + 2U * m);
    }
    std::copy(bounds.planar.begin(), bounds.planar.end(), out.planar);
    std::copy(bounds.angular.begin(), bounds.angular.end(), out.angular);
    std::copy(bounds.equivalent.begin(), bounds.equivalent.end(), out.equivalent);
    out.centripetal = bounds.centripetal;
  }
  return true;
}

int propose(
  TeleopPlanner & planner, cs::TransitionStatus status, const cs::TransitionPlan & plan,
  const cs::BodyVector & target, double horizon_s, TeleopRequest & output)
{
  if (status != cs::TransitionStatus::ready) {
    return TELEOP_FAILED;
  }
  if (plan.has_stop) {
    return TELEOP_NEEDS_STOP;
  }
  auto & candidate = planner.candidate;
  if (!cs::export_request(planner.geometry, planner.limits, plan, 0.0, candidate.request)) {
    return TELEOP_FAILED;
  }
  // A steering shape that skips a phase still exports it, with a duration near 1e-17 s that the
  // receiver cannot order on its timeline.
  auto & request = candidate.request;
  const auto last = std::remove_if(
    request.segments.begin(), request.segments.begin() + static_cast<std::ptrdiff_t>(request.count),
    [](const cs::PolynomialSegment & segment) { return segment.duration_s < 1e-6; });
  request.count = static_cast<std::size_t>(last - request.segments.begin());
  if (
    cs::admit_trajectory(planner.geometry, request, planner.limits, candidate.admitted) !=
      cs::BuildStatus::ready ||
    !stoppable(candidate.admitted, candidate.admitted.track_end_s, planner.limits) ||
    !window(planner, candidate, 0.0, horizon_s, output)) {
    return TELEOP_FAILED;
  }
  candidate.target = target;
  planner.renewal = false;
  planner.have_candidate = true;
  return TELEOP_READY;
}
}  // namespace

TeleopPlanner * teleop_create(const TeleopConfiguration * configuration)
{
  if (configuration == nullptr) {
    return nullptr;
  }
  const auto & c = *configuration;
  std::unique_ptr<TeleopPlanner> planner(new (std::nothrow) TeleopPlanner);
  if (!planner) {
    return nullptr;
  }
  auto & l = planner->limits;
  for (std::size_t i = 0; i < 4U; ++i) {
    planner->geometry.locations[i] = {c.module_x[i], c.module_y[i]};
    // The published steering range already excludes the safety margin.
    auto & steering = planner->geometry.steering[i];
    steering.minimum_rad = c.steering_min[i];
    steering.maximum_rad = c.steering_max[i];
    steering.margin_rad = 0.0;
    l.modules[i] = {c.steering_rate[i],        c.steering_acceleration[i],
                    c.steering_jerk[i],        c.wheel_speed[i],
                    c.wheel_acceleration[i],   c.steering_braking_acceleration[i],
                    c.steering_braking_jerk[i]};
  }
  l.linear_speed = c.linear_speed;
  l.angular_speed = c.angular_speed;
  l.linear_acceleration = c.linear_acceleration;
  l.angular_acceleration = c.angular_acceleration;
  l.equivalent_jerk = c.equivalent_jerk;
  l.linear_deceleration = c.linear_deceleration;
  l.braking_jerk = c.braking_jerk;
  l.centripetal_acceleration = c.centripetal_acceleration;
  return cs::valid_limits(l) ? planner.release() : nullptr;
}

void teleop_destroy(TeleopPlanner * planner)
{
  delete planner;
}

int teleop_start(
  TeleopPlanner * planner, const double * steering_angle, const double * target, double horizon_s,
  TeleopRequest * output)
{
  planner->have_candidate = false;
  const auto wanted =
    cs::feasible_target(planner->geometry, planner->limits, {target[0], target[1], target[2]});
  cs::TransitionPlan plan{};
  const auto status = cs::plan_from_rest(
    planner->geometry, planner->limits,
    {steering_angle[0], steering_angle[1], steering_angle[2], steering_angle[3]}, wanted,
    planner->options, plan);
  return propose(*planner, status, plan, wanted, horizon_s, *output);
}

int teleop_continue(
  TeleopPlanner * planner, double at_s, const double * target, int allow_change, double horizon_s,
  TeleopRequest * output)
{
  planner->have_candidate = false;
  if (!planner->have_plan) {
    return TELEOP_FAILED;
  }
  const auto & committed = planner->committed;
  const double from = planner->origin_s + at_s;
  const auto wanted =
    cs::feasible_target(planner->geometry, planner->limits, {target[0], target[1], target[2]});
  if (!within(wanted, committed.target, 0.0, kSameTarget)) {
    const bool small = within(wanted, committed.target, kSmallChange, 0.0);
    int status = TELEOP_NEEDS_STOP;
    if (allow_change != 0 && !steering_at(committed.request, from)) {
      cs::TransitionPlan plan{};
      const auto planned = cs::plan_from_motion(
        planner->geometry, planner->limits, committed.admitted,
        std::min(from, committed.admitted.track_end_s), wanted, planner->options, plan);
      status = propose(*planner, planned, plan, wanted, horizon_s, *output);
    }
    if (status == TELEOP_READY) {
      return status;
    }
    if (!small) {
      return TELEOP_NEEDS_STOP;
    }
  }
  if (!window(*planner, committed, from, horizon_s, *output)) {
    return TELEOP_FAILED;
  }
  planner->renewal = true;
  planner->renewal_at_s = from;
  planner->have_candidate = true;
  return TELEOP_READY;
}

void teleop_commit(TeleopPlanner * planner)
{
  if (!planner->have_candidate) {
    return;
  }
  if (planner->renewal) {
    planner->origin_s = planner->renewal_at_s;
  } else {
    planner->committed = planner->candidate;
    planner->origin_s = 0.0;
  }
  planner->have_plan = true;
  planner->have_candidate = false;
}

double teleop_handoff(const TeleopPlanner * planner, double at_s)
{
  if (!planner->have_plan) {
    return at_s;
  }
  const auto & request = planner->committed.request;
  double end = -planner->origin_s;
  for (std::size_t i = 0; i + 1U < request.count; ++i) {
    end += request.segments[i].duration_s;
    if (at_s < end && end - at_s < kSliver) {
      return end + 1e-6;
    }
  }
  return at_s;
}
