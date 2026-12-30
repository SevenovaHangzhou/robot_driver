#ifndef CHASSIS_TELEOP_HPP_
#define CHASSIS_TELEOP_HPP_

// Manual driving of a trajectory-mode chassis: C interface called by the web through ctypes.
// Planning, limits and stopping reserve come from ctrl_swerve; nothing here talks to ROS.

#include <cstdint>

extern "C" {
// Effective limits of one activation, copied from SwerveTrajectoryConfiguration.
struct TeleopConfiguration
{
  double module_x[4], module_y[4];
  double steering_min[4], steering_max[4];
  double steering_rate[4], steering_acceleration[4], steering_jerk[4];
  double wheel_speed[4], wheel_acceleration[4];
  double steering_braking_acceleration[4], steering_braking_jerk[4];
  double linear_speed, angular_speed, linear_acceleration, angular_acceleration;
  double equivalent_jerk, linear_deceleration, braking_jerk, centripetal_acceleration;
};

// One SwerveTrajectorySegment with its bounds, in message order.
struct TeleopSegment
{
  std::uint8_t kind;
  double duration_s;
  double vx[6], vy[6], omega[6];
  double steering_angle[4], steering_rate[4], steering_acceleration[4];
  double steering_coefficients[24];
  double steering_min_angle[4], steering_max_angle[4];
  double steering_derivative_bounds[12], wheel_derivative_bounds[8];
  double planar[3], angular[3], equivalent[3], centripetal;
};

struct TeleopRequest
{
  std::uint32_t count;
  double track_end_s;
  TeleopSegment segments[16];
};

enum TeleopStatus : int {
  TELEOP_READY = 0,
  TELEOP_NEEDS_STOP = 1,  // the change cannot be made while moving: stop, then plan from rest
  TELEOP_FAILED = 2
};

struct TeleopPlanner;
TeleopPlanner * teleop_create(const TeleopConfiguration * configuration);
void teleop_destroy(TeleopPlanner * planner);

// Each call prepares a candidate whose normal tracking ends after horizon_s, so that motion ends
// by itself when it is not renewed. teleop_commit makes the candidate the base of later calls and
// must follow the installation receipt.
int teleop_start(
  TeleopPlanner * planner, const double * steering_angle, const double * target, double horizon_s,
  TeleopRequest * output);
// Continue the committed plan at at_s (from teleop_handoff) towards target. A small stick change that
// has no continuous transition yet keeps the committed motion for now; a large one asks for a stop.
// allow_change false only renews, for use after the chassis rejected a changed plan.
int teleop_continue(
  TeleopPlanner * planner, double at_s, const double * target, int allow_change, double horizon_s,
  TeleopRequest * output);
void teleop_commit(TeleopPlanner * planner);
// Earliest usable handoff at or after at_s: never leaves a sliver of a segment in front.
double teleop_handoff(const TeleopPlanner * planner, double at_s);
}

#endif  // CHASSIS_TELEOP_HPP_
