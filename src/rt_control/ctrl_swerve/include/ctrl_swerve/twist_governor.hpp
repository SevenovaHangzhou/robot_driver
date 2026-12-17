#ifndef CTRL_SWERVE__TWIST_GOVERNOR_HPP_
#define CTRL_SWERVE__TWIST_GOVERNOR_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "ctrl_swerve/coordinated_trajectory.hpp"

namespace ctrl_swerve::coordinated
{
// Deterministic worker-side planner turning a requested body twist into one common reference.
// Equal inputs give equal plans, so a navigation predictor can call the same function.

struct GovernorOptions
{
  // Bounded duration search: geometric ladder, then bisection between its bracketing rungs.
  // Quintic transitions search the duration; S-curve transitions search a fraction of the
  // limit-derived peak acceleration and jerk, from 1 down to minimum_limit_scale.
  double minimum_transition_s{0.05};
  double maximum_transition_s{30.0};
  double minimum_limit_scale{0.05};
  std::size_t ladder_rungs{24U};
  std::size_t bisection_steps{5U};
  // Longest certified emergency stop a transition may leave behind. The shortest admitted
  // transition otherwise saturates a limit and its conservative stop law becomes unbounded.
  // Must exceed the physical stop time of the largest commanded twist (speed / acceleration).
  double maximum_stop_s{5.0};
  // A3: branches whose rest-to-rest distance is within this window prefer more limit clearance.
  double branch_hysteresis_rad{0.0523598775598298873};
};

// Symmetric seven-phase jerk profile from rest to rest over one common steering distance.
struct SteeringShape
{
  std::array<double, 7> duration_s{};
  std::array<double, 7> jerk{};
  std::array<double, 7> start_position{};
  std::array<double, 7> start_velocity{};
  std::array<double, 7> start_acceleration{};
  double total_s{0.0};
  double distance_rad{0.0};
};

// Shortest admitted transition found by the bounded search. A rejected duration of zero means
// the first ladder rung was already admitted. This is not a proof of time optimality.
struct DurationSearch
{
  double admitted_s{0.0};
  double rejected_s{0.0};
};

enum class TransitionStrategy : std::uint8_t
{
  direct,              // one common transition from the current moving state
  stop,                // common-phase stop only (zero target)
  steer_restart,       // from rest: synchronized steering, then a common start
  stop_steer_restart   // common-phase stop, synchronized steering, then a common start
};

enum class TransitionStatus : std::uint8_t { ready, invalid_input, infeasible };

// Segments run in the fixed order stop -> steer -> motion; absent segments are skipped.
// The last present segment holds its final state, so the plan is valid for any t >= 0.
// motion is a chain: the transition (three S-curve phases when every wheel keeps its heading
// and the start has no acceleration, otherwise one quintic) and a constant-target hold that
// carries the stopping reserve. track_end_s is the end of the transition.
struct TransitionPlan
{
  TransitionStrategy strategy{TransitionStrategy::direct};
  bool has_stop{false}, has_steer{false}, has_motion{false};
  Trajectory stopping{};
  PhaseStop stop{};
  std::array<double, kSwerveModuleCount> steer_from{};
  std::array<double, kSwerveModuleCount> steer_ratio{};
  SteeringShape steer{};
  Trajectory motion{};
  DurationSearch search{};
  double time_to_target_s{0.0};
};

// Uniformly scales a requested twist (keeping direction and path curvature) until body speed,
// yaw rate, every wheel speed and the centripetal bound hold. Every planner entry applies it,
// so a target beyond the limits is slowed down instead of being rejected.
[[nodiscard]] BodyVector feasible_target(
  const Geometry & geometry, const Limits & limits, const BodyVector & requested) noexcept;

// Every exported replacement uses ordinary TRACK limits. Only a common-phase stop uses
// braking_limits() (linear_deceleration and braking_jerk).
// Plan from an active motion chain sampled at phase_s (clamped by the caller into
// [0, active.track_end_s]). A1 compares the direct transition with stop-steer-restart and keeps
// the shorter time to target; A2 is the bounded search; A3 is the restart branch choice.
[[nodiscard]] TransitionStatus plan_from_motion(
  const Geometry & geometry, const Limits & limits, const Trajectory & active, double phase_s,
  const BodyVector & target, const GovernorOptions & options, TransitionPlan & output) noexcept;

// Plan from rest with known continuous steering angles and zero steering rate/acceleration.
[[nodiscard]] TransitionStatus plan_from_rest(
  const Geometry & geometry, const Limits & limits,
  const std::array<double, kSwerveModuleCount> & angles, const BodyVector & target,
  const GovernorOptions & options, TransitionPlan & output) noexcept;

// Earliest plan time >= elapsed_s from which plan_from_plan may branch: stop and steering
// segments always run to their end, a motion segment or the final rest may branch anywhere.
[[nodiscard]] double next_replan_s(const TransitionPlan & plan, double elapsed_s) noexcept;

// Branch from an executing plan at elapsed_s (must equal next_replan_s(plan, elapsed_s)).
// The new plan starts at its own time zero with exactly the base plan's state at elapsed_s.
[[nodiscard]] TransitionStatus plan_from_plan(
  const Geometry & geometry, const Limits & limits, const TransitionPlan & base,
  double elapsed_s, const BodyVector & target, const GovernorOptions & options,
  TransitionPlan & output) noexcept;

// RT-safe: fixed work, no allocation. Failure leaves output unchanged.
[[nodiscard]] bool sample_plan(
  const TransitionPlan & plan, double elapsed_s, Sample & output) noexcept;

// RT-safe emergency stop without interval arithmetic. A motion segment brakes on its common
// phase using the certified stop reserve; stop and steering segments (no wheel rolling while
// steering) run to their end. The plan never continues past the stop.
struct PlanStop
{
  bool braking{false};
  PhaseStop stop{};
  double started_s{0.0};
  double segment_end_s{0.0};
  double duration_s{0.0};
};
[[nodiscard]] bool begin_plan_stop(
  const TransitionPlan & plan, double elapsed_s, const Limits & limits, PlanStop & output) noexcept;
// since_s is measured from the stop request; the final rest state is held afterwards.
[[nodiscard]] bool sample_plan_stop(
  const TransitionPlan & plan, const PlanStop & stop, double since_s, Sample & output) noexcept;

// A3: a wheel rolling along (tx, ty) may use any heading congruent modulo pi inside the
// commandable interval [minimum + margin, maximum - margin]. Picks the shortest steering move
// from current; candidates within hysteresis of the shortest prefer more limit clearance.
// A stationary wheel (tx = ty = 0) keeps current. false: no admissible heading or non-finite
// input; chosen is then unchanged. Navigation rollouts use the same rule.
[[nodiscard]] bool restart_heading(const SteeringAngleLimits & limit, double current,
  double tx, double ty, double hysteresis, double & chosen) noexcept;

[[nodiscard]] bool build_steering_shape(
  double distance_rad, double speed, double acceleration, double jerk,
  SteeringShape & output) noexcept;

// The plan as REPLACE geometry for the typed trajectory interface: STEER segments for the
// synchronized steering, then the motion chain. The target twist is held and tracked for
// cruise_s after the time to target (track_end_s = time to target + cruise_s), and the hold
// continues to cover braking from the TRACK deadline. A plan that starts with a stop cannot
// be sent (send STOP, then REPLACE from HOLDING); neither can a pure rest plan. Sampling the
// admitted request reproduces sample_plan up to rounding.
[[nodiscard]] bool export_request(const Geometry & geometry, const Limits & limits,
  const TransitionPlan & plan, double cruise_s, TrajectoryRequest & output,
  Trajectory * admitted = nullptr) noexcept;
}  // namespace ctrl_swerve::coordinated

#endif  // CTRL_SWERVE__TWIST_GOVERNOR_HPP_
