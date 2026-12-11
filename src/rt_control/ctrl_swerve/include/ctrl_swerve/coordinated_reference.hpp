#ifndef CTRL_SWERVE__COORDINATED_REFERENCE_HPP_
#define CTRL_SWERVE__COORDINATED_REFERENCE_HPP_

#include <array>
#include <cstddef>
#include <optional>

#include "ctrl_swerve/swerve_kinematics.hpp"

namespace ctrl_swerve::coordinated
{

using BodyVector = std::array<double, 3>;  // Body-frame vx, vy, omega, or phase derivatives.
using Polynomial = std::array<double, 6>;  // Increasing powers of phase s/transition_s.

struct Geometry
{
  std::array<Translation2d, kSwerveModuleCount> locations{};
  std::array<SteeringAngleLimits, kSwerveModuleCount> steering{};
};

// A coherent TRACK boundary; explicit steering derivatives disambiguate zero wheel speed.
struct Seed
{
  BodyVector velocity{};
  BodyVector acceleration{};
  BodyVector jerk{};
  std::array<double, kSwerveModuleCount> steering_angle{};
  std::array<double, kSwerveModuleCount> steering_rate{};
  std::array<double, kSwerveModuleCount> steering_acceleration{};
};

struct ModuleLimits
{
  double steering_speed{0.0};
  double steering_acceleration{0.0};
  double steering_jerk{0.0};
  double wheel_speed{0.0};
  double wheel_acceleration{0.0};
  // Steering acceleration and jerk bounds of every stop (see braking_limits): the stop law
  // needs headroom above what the steering S-curve itself uses.
  double steering_braking_acceleration{0.0};
  double steering_braking_jerk{0.0};
};

// Every limit must be explicitly finite and strictly positive; zero is not an unlimited default.
struct Limits
{
  std::array<ModuleLimits, kSwerveModuleCount> modules{};
  double linear_speed{0.0};
  double angular_speed{0.0};
  double linear_acceleration{0.0};
  double angular_acceleration{0.0};
  double equivalent_jerk{0.0};
  // Planar acceleration bound of a braking transition and of every stop.
  double linear_deceleration{0.0};
  // Equivalent-norm jerk bound of every stop. A stop starts while the transition still uses
  // up to equivalent_jerk, so the stop law needs this headroom above it.
  double braking_jerk{0.0};
  // |omega| * |(vx, vy)|: the centripetal part of the ground-frame acceleration, which the
  // body-frame derivative U' does not contain. Bounds tipping in steady turns.
  double centripetal_acceleration{0.0};
};

[[nodiscard]] bool valid_limits(const Limits & limits) noexcept;
// The stop limits: linear_deceleration, braking_jerk and each module's steering braking
// acceleration/jerk replace the transition bounds.
[[nodiscard]] Limits braking_limits(const Limits & limits) noexcept;

struct ModuleJet
{
  double angle{0.0};
  double angle_d1{0.0};
  double angle_d2{0.0};
  double angle_d3{0.0};
  double speed{0.0};
  double speed_d1{0.0};
};

struct ReferenceJet
{
  BodyVector velocity{};
  BodyVector velocity_d1{};
  BodyVector velocity_d2{};
  std::array<ModuleJet, kSwerveModuleCount> modules{};
};

struct ModuleBounds
{
  double minimum_angle{0.0};
  double maximum_angle{0.0};
  std::array<double, 3> steering_derivatives{};
  std::array<double, 2> wheel_derivatives{};
};

struct ReferenceBounds
{
  std::array<ModuleBounds, kSwerveModuleCount> modules{};
  // Bounds on U, U', U''; equivalent norm uses the farthest module radius.
  std::array<double, 3> planar{};
  std::array<double, 3> angular{};
  std::array<double, 3> equivalent{};
  // Bound on |omega| * |U| (centripetal acceleration).
  double centripetal{0.0};
};

// Ordinary TRACK admission, independent of the larger limits reserved for STOP.
[[nodiscard]] bool track_admitted(const ReferenceBounds & bounds, const Limits & limits) noexcept;

namespace detail
{
struct WheelChart
{
  // Collinear paths use a signed scalar polynomial and a constant angle, including reversal/ICR.
  bool collinear{true};
  double fixed_angle{0.0};
  Polynomial signed_speed{};
  // Non-collinear paths: Q = direction * u^start_order * (1-u)^end_order * (x,y).
  Polynomial x{};
  Polynomial y{};
  unsigned int start_order{0U};
  unsigned int end_order{0U};
  double direction{1.0};
  double angle_center{0.0};
  // In-place steering (STEER segments): zero wheel speed, angle = sum(angle[k] * u^k).
  bool steering_only{false};
  Polynomial angle{};
};
}  // namespace detail

// Worker-built value: coefficients, charts, terminal state and envelope remain immutable.
struct Reference
{
  Geometry geometry{};
  double duration_s{0.0};
  double transition_s{0.0};
  double rotation_radius_m{0.0};
  std::array<Polynomial, 3> velocity_coefficients{};
  std::array<detail::WheelChart, kSwerveModuleCount> wheel_charts{};
  ReferenceBounds envelope{};
  // Exact bounds of the constant-target hold after transition_s (generated references only).
  // A stop that starts there only has to cover this remaining domain, not the transition.
  ReferenceBounds tail_envelope{};
  ReferenceJet terminal{};
  // A conservative TRACK endpoint; the remaining geometry is available to online stopping.
  double track_end_s{0.0};
};

enum class BuildStatus
{
  ready,
  invalid_input,
  needs_reorientation,
  steering_limit,
  unresolved_bounds,
  outside_stop_domain,
  dynamic_limit
};

struct BuildResult
{
  BuildStatus status{BuildStatus::invalid_input};
  std::optional<Reference> reference{};
};

// Worker-side quintic transition plus constant-twist stopping reserve. No implicit branch flips.
[[nodiscard]] BuildResult generate_common_reference(
  const Geometry & geometry, const Seed & start, const BodyVector & target,
  double transition_s, const Limits & limits) noexcept;

// Cheap necessary condition for generate_common_reference(...).status == ready: the same
// transition sampled at fixed points against every track limit. false proves rejection;
// true proves nothing. Used to skip interval certification of clearly infeasible durations.
[[nodiscard]] bool sampled_admissible(
  const Geometry & geometry, const Seed & start, const BodyVector & target,
  double transition_s, const Limits & limits) noexcept;

// All derivatives are with respect to phase s in seconds, not normalized polynomial time.
[[nodiscard]] bool evaluate_reference(
  const Reference & reference, double phase_s, ReferenceJet & output) noexcept;

// Bounded interval calculation, not a point-sampling check. Failure never yields partial bounds.
[[nodiscard]] bool bound_reference(
  const Reference & reference, double first_s, double last_s, ReferenceBounds & output) noexcept;

struct Phase
{
  double position_s{0.0};
  double rate{1.0};
  double acceleration{0.0};
  double jerk{0.0};
};

struct Sample
{
  BodyVector velocity{};
  BodyVector acceleration{};
  BodyVector jerk{};
  std::array<double, kSwerveModuleCount> steering_angle{};
  std::array<double, kSwerveModuleCount> steering_rate{};
  std::array<double, kSwerveModuleCount> steering_acceleration{};
  std::array<double, kSwerveModuleCount> steering_jerk{};
  std::array<double, kSwerveModuleCount> wheel_speed{};
  std::array<double, kSwerveModuleCount> wheel_acceleration{};
};

[[nodiscard]] bool sample_reference(
  const Reference & reference, const Phase & phase, Sample & output) noexcept;

// Applies the P0 sufficient inequalities at TRACK phase rate=1 and phase acceleration=0,
// always with braking_limits(limits). The phase rate never exceeds one while stopping, so
// the centripetal bound (proportional to rate squared) only decreases.
// Zero means the complete bounded interval is stationary; nullopt means no admitted stop law.
[[nodiscard]] std::optional<double> conservative_stop_duration(
  const ReferenceBounds & bounds, const Limits & limits) noexcept;

struct PhaseStop
{
  double initial_phase_s{0.0};
  double duration_s{0.0};
};

enum class StopStatus { ready, already_stopped, invalid_input, outside_stop_domain };

struct StopResult
{
  StopStatus status{StopStatus::invalid_input};
  std::optional<PhaseStop> stop{};
};

[[nodiscard]] StopResult begin_stop(
  const Reference & reference, double phase_s, const Limits & limits) noexcept;
[[nodiscard]] std::optional<Phase> evaluate_stop(
  const PhaseStop & stop, double elapsed_s) noexcept;
[[nodiscard]] bool sample_stop(
  const Reference & reference, const PhaseStop & stop, double elapsed_s, Sample & output) noexcept;

}  // namespace ctrl_swerve::coordinated

#endif  // CTRL_SWERVE__COORDINATED_REFERENCE_HPP_
