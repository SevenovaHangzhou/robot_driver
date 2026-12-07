# ctrl_swerve

Protocol-independent four-module swerve algorithms and a ROS 2 Humble
`ctrl_swerve/SwerveController` plugin. Modules are indexed in wiring order
(`module_1..4`); front/rear and left/right labels are derived from each module's
calibrated `module_x/module_y`, never from the index. On `Alfa_V3-Advantech-01`
module 1..4 are FL, FR, RL, RR (user 2026-11-25, ELECTRI-247; supersedes the
2026-11-16 corner assignment). Steering rings remain 3/5/7/9.
See [NOTICE.md](NOTICE.md) for the exact source revision of the migrated math.

## Implemented

- Chassis discretization, inverse/forward kinematics, mechanical-interval steering
  branch selection with hysteresis, bounded steering slew, speed desaturation and
  alignment/cosine gating.
- Measured wheel-position-increment odometry, measured twist and optional IMU
  yaw/rate with wheel-yaw fallback and continuity on source changes.
- Fixed-size least-squares residual checking rejects an inconsistent wheel from
  measured twist and position odometry, reports its location-derived FL/FR/RL/RR label and
  inflates covariance while the rejection is active.
- Navigation contract: four steering-position (CSP) and four wheel-velocity (CSV)
  commands. The controller owns no standalone bus thread, EtherCAT master or motor
  enable/controlword writer.
- Explicit geometry/travel/feedback validation, stop-on-invalid-feedback behavior,
  local command timeout and activation-generation isolation of queued commands.
- Installed plugin and non-runnable [configuration template](config/controller.draft.yaml).

The new package does not contain the old motor protocol, `rezero`, MIT gain
parameters or wheel torque-feedforward calculation. Legacy gain parameters are
rejected rather than silently accepted. Kinco's internal loops are tuned through
the hardware configuration/commissioning process, not by this controller.

## Chassis Velocity S-Curve

`max_linear_acceleration` bounds the XY acceleration norm; `max_angular_acceleration`
bounds yaw acceleration separately. `max_body_jerk` retains the norm bound on
`(vx, vy, omega * R)`, with `R` the farthest module radius. These replace the old
combined `max_body_acceleration` parameter; regenerate deployed artifacts rather
than reusing old runtime YAML. The template uses 1 m/s translation, 1 m/s² XY
acceleration, 0.8 rad/s ordinary yaw, π/8 rad/s² ordinary yaw acceleration and
4 m/s³ equivalent-radius jerk. Actual stopping distance requires hardware acceptance.

Ruckig uses fixed three-axis velocity inputs before inverse kinematics. Steering
is planned while wheels wait at zero, then velocity shaping starts after the
selected alignment gate releases. The default `steer_while_driving` mode retains
cosine compensation and a 90-degree target-minus-actual error gate; the 5/3-degree
threshold/release hysteresis applies only to explicitly selected `align_first`.

Normal zero-velocity commands use the same S-curve to stop. The 500 ms command
watchdog, alignment stops, and invalid-feedback stops retain their existing stop
policies; they are not delayed to preserve comfort jerk bounds. Cosine compensation,
wheel-speed saturation and per-wheel acceleration limits still apply downstream,
so the body shaper is not a guarantee of exact wheel coordination in every transient.
Odometry continues to use measured wheel feedback, never the smoothed command.

Navigation must account for the shaping delay and measured stopping distance.
On rotation authorization revocation, the advertised limits change immediately.
The user-approved reference policy (2026-11-25, #339) retains shaping state:
outward angular acceleration may briefly persist while the new acceleration
bound and jerk trajectory converge. Angular velocity is not hard-clipped and
must converge to the ordinary limit; translation from a pure spin waits until
both ordinary angular velocity and acceleration bounds permit it. Emergency
stops retain priority. This replaces the initial PR336 policy that immediately
cleared outward angular acceleration, which did not match the published predictor.

## Offline coordinated-reference core

`coordinated_reference.hpp`, `coordinated_reference.cpp` and `coordinated_stop.cpp`
provide shared generation/stopping math. `coordinated_trajectory` admits and evaluates
up to 16 transmitted quintic segments without changing their coefficients or timing.
This is a centered-wheel kinematic baseline, not a contact-offset, traction or
hardware stopping-distance model.

- `generate_common_reference` constructs a fixed-duration quintic body-twist
  transition from a coherent `Seed`, including explicit steering rate/acceleration
  at zero wheel speed. A constant-target geometric tail reserves stopping coverage,
  so the target is reachable at `track_end_s`, before the geometry expires.
- Wheel angles stay on one continuous physical branch. Signed wheel speed handles
  collinear reversal and stationary ICR wheels. Incompatible zero-speed departures,
  unresolved interior zeros or a zero-speed endpoint with nonzero steering derivatives
  reject the candidate; they never introduce an epsilon speed or a branch jump.
- Worker-side, outward-rounded polynomial interval bounds cover the complete
  transition and tail. Effective steering bounds include the caller's margin;
  every dynamic limit is explicitly finite and positive. No device values are supplied.
- `begin_stop` uses the cached full-domain envelope and remaining geometry to solve
  fixed-size sufficient inequalities. `evaluate_stop` applies a two-part analytic
  phase-jerk law; `sample_stop` uses the same reference and chain-rule evaluation.
  Steering continues during braking, then wheel speed and steering rate/acceleration
  reach zero together. Rest may cancel a nonzero jerk without initiating motion.
- Treat a generated `Reference` as immutable. `track_end_s` is a geometric TRACK
  boundary, not permission to extend a command deadline or to resume after stopping.

Optimization belongs to Navigation, before its final collision check. The driver
does not contain an optimizer. `command_mode=trajectory` selects the typed public
trajectory input instead of `cmd_vel` and terminal-rotation intent; default `velocity`
is unchanged. The motor interface remains steering CSP / drive CSV, not FJT.

The non-real-time worker validates one candidate into an inactive fixed-capacity
slot. The real-time executor checks the same activation/epoch, reference continuity,
physical rest for a HOLDING departure and original handoff time before switching.
STOP invalidates old epochs without waiting for interval validation. Tracking stops
one maximum update period before geometry/authorization exhaustion, using the same
shared path and cached bounds. Feedback faults retain the existing protection chain.

Trajectory mode requires finite dynamic limits and explicit
`trajectory_handoff_lead_s`, `trajectory_clock_error_bound_s`,
`trajectory_clock_jump_tolerance_s`, `trajectory_stopped_steering_rate` and
`trajectory_clock_synchronized`. Unconfirmed synchronization forbids REPLACE, not STOP.
Effective immutable geometry and limits are published with the typed execution state.
The old 91-field predictor output is marked not ready in trajectory/governed modes; do not
interpret it as a compatible trajectory snapshot. Measured joint feedback has a separate
mode-independent health condition: healthy trajectory mode publishes measured positions and
wheel rates, while steering rates remain NaN until two distinct fresh encoder observations.
Fault, deactivation and invalid feedback never manufacture stopped evidence.

The `chassis_trajectory` physical profile and scope select `swerve_trajectory_controller`
through the normal composer/bringup path, using the selected unit calibration. The existing
velocity profiles are unchanged. A single YAML parameter source explicitly overlays
`config/trajectory.draft.yaml` on the base policy; duplicate keys from different sources
remain errors. The candidate starts with `trajectory_clock_synchronized=false`: verify clocks
and calibration before confirming synchronization, regenerating the artifact and activating.
The runtime consumes the generated `controllers.yaml`, not a draft file.

Ordinary TRACK derivatives are checked before the independent STOP reserve. Motion and STEER
segments exceeding ordinary bounds return `REASON_LIMIT`, even when the braking capability
could support them. STOP retains its separate acceleration/jerk limits. Both coordinated
modes require a positive finite `max_wheel_jerk` and the same sufficient capability check.

Segments are `MOTION` (body-twist polynomials) or `STEER` (user 2026-12-03): all body
coefficients zero and one angle polynomial per module, so synchronized in-place steering
travels in the same request as the restart. STEER segments are bounded, stop-certified and
sampled like any other segment: an emergency stop during steering slows the common steering
phase to rest, and no wheel rolls. At seams body velocity and acceleration must match,
while body jerk may step (a jerk-limited S-curve is piecewise constant jerk); steering
angle, rate and acceleration continuity is still checked, at admission and at handoff.
`twist_governor::export_request` turns a governor plan (without a leading stop) into this
REPLACE geometry: STEER segments, the motion chain, and a hold that tracks the target for a
caller-chosen cruise time and then covers the stop law of the whole request. Every STEER
segment must leave stop-law headroom; stops use `max_steering_braking_acceleration` and
`max_steering_braking_jerk`, so with enough braking headroom the synchronized steering runs
at its full limits (kept 1e-4 inside so the interval enclosure can certify a shape that
cruises at the steering-rate limit). Otherwise it backs off to the largest fraction that fits
`governor_maximum_stop_s`. `restart_heading` publishes the A3 branch rule for navigation.

The new IDL is owned by the isolated `robot_interfaces` trajectory-contract worktree.
Build against that local interface overlay for offline integration; do not deploy or
invent a dependency SHA before the contract is reviewed and published. The supplied
FollowMPPI handoff is a historical reference subset, not the current complete planner.
No production Navigation optimizer or collision-check integration is claimed here.
Hardware timing, tracking envelopes and physical braking still require qualification.

## Governed Twist mode

`command_mode=governed` keeps the `/rt/base/cmd_vel` input but executes it through
`twist_governor` instead of the velocity S-curve. Every target change becomes one
coordinated plan for all four wheels: either a direct common transition, or a
common-phase stop, a synchronized steering S-curve with no wheel rolling, and a common
restart, whichever reaches the target first (A1). Restart headings take the shortest θ+kπ
branch inside the steering limits, preferring limit clearance within the hysteresis window
(A3). The terminal-rotation authorization of velocity mode does not exist here (user
2026-12-02): pure spins use the same angular limits as everything else. Equal inputs produce
equal plans, so a predictor can call the same functions.

- The motion is a chain of polynomial segments plus a constant-target hold that carries the
  stopping reserve. When every wheel keeps its heading and the start has no acceleration (a
  start after synchronized steering, a speed change or stop on the same instantaneous
  centre), the transition is a three-phase jerk-limited S-curve along the straight velocity
  line. Otherwise (heading changes, replans during acceleration) it is one quintic, which
  keeps steering acceleration continuous. A2 is a bounded ladder-plus-bisection search: over
  the duration for quintics, over a fraction of the limit-derived acceleration and jerk for
  S-curves (jerk alone, or both; the faster admitted result wins).

- A non-RT worker in `twist_executor` plans from the executing plan at
  `latest RT time + governor_handoff_lead_s`. Stop and steering segments always finish
  first; a motion segment can be replanned at any time. The RT step only samples plans,
  checks continuity and switches at the handoff time. It never plans.
- When the newest Twist is older than `governor_command_timeout_s` (default 0.5 s), the
  RT step brakes the moving plan by itself: a motion segment follows its certified
  common-phase stop law, and a steering segment finishes (no wheel rolls while steering).
  A non-finite Twist is treated as a zero target. After a feedback block, the controller
  resumes from the held angles and ignores Twists received before the block.
- Each admitted transition must leave an emergency stop no longer than
  `governor_maximum_stop_s` (default 5 s). Without that cap the shortest transition
  saturates a limit and its conservative stop law becomes unbounded (hours). Stops use
  `max_linear_deceleration`, `max_braking_jerk` and the steering braking acceleration/jerk;
  this headroom above the transition limits is what lets S-curves and synchronized steering
  run at their full limits. A stop only bounds the remaining segments
  (`Trajectory::remaining`), so a stop from the hold is much shorter than the cap.
- Requested twists are scaled uniformly (direction and path curvature kept) into the speed,
  yaw-rate, wheel-speed and centripetal bounds by `feasible_target`, 1e-4 inside each bound
  so the interval enclosure can certify the result. Scaling removes excessive target speed;
  geometry, ordinary derivative limits and stopping reserve can still reject a transition.
- Ground-frame acceleration has two parts. Every ordinary replacement, including a lower
  target speed, bounds the body-frame derivative U' by `max_linear_acceleration`. Only the
  common-phase STOP uses `max_linear_deceleration`. The centripetal part |ω|·|v| is bounded
  by `max_centripetal_acceleration` over every bounding piece. These are separate bounds,
  not a certificate for the combined ground-frame acceleration or tipping stability.
- There is no per-wheel jerk bound in the envelope. Configuration proves it instead:
  √2·max(`max_body_jerk`, `max_braking_jerk`) + (max(acceleration, deceleration) +
  R·`max_angular_acceleration`)·`max_steering_slew` must not exceed `max_wheel_jerk`, or
  either governed or trajectory mode is rejected (zero is not an unlimited default).
- `governor_handoff_lead_s` has no default. It must exceed the worst planning time on
  the target machine. Diagnostics report `governor_last_plan_ms`/`governor_max_plan_ms`.
- `config/governed.draft.yaml` holds the governed profile (user 2026-12-02/03): 1.2 m/s,
  1.0 rad/s, wheels 1.2 m/s / 2 m/s² / 8 m/s³, 0.5 m/s² acceleration, 1.0 m/s²
  deceleration, 1.0 rad/s², 0.5 m/s² centripetal, 1.0 m/s³ jerk, 2.0 m/s³ braking jerk,
  steering 60°/s, 180°/s², 450°/s³ with 270°/s² / 900°/s³ steering braking. The steering
  braking values exceed the operator caps and the verified 500°/s³; bench-verify steering
  tracking during a stop first. The following historical measurements were taken on an Intel
  Core Ultra 9 275HX before the 2026-12-07 ordinary TRACK admission fix; they are not current
  timing guarantees (especially for lower-speed replacements).

  | Case | To target | Plan |
  |---|---|---|
  | rest → 0.5 m/s | 1.50 s | 2 ms |
  | rest → 1.2 m/s | 2.90 s | 2 ms |
  | rest → crab 0.5 m/s (90° synchronized steering 2.23 s) | 3.73 s | 4 ms |
  | rest → diagonal 45° | 2.97 s | 5 ms |
  | rest → spin 1.0 rad/s | 3.58 s | 22 ms |
  | 1.2 → 0.6 m/s | 2.15 s | 19 ms |
  | 1.2 m/s → curve (quintic) | 1.07 s | 5 ms |
  | 1.2 m/s → crab 0.5 m/s (quintic) | 4.71 s | 36 ms |
  | 1.2 m/s → stop | 2.40 s | 22 ms |

  A stop from the hold at 1.2 m/s takes 2.40 s; a stop inside an acceleration takes up to
  the 5 s cap. The IPC has not been measured.
- Tracking still uses `update_reference`, which latches a hold fault when the measured
  steering angle differs from the reference by more than `max_encoder_difference`.

## Hardware Interface Contract

| Component | Commands claimed | States consumed |
| --- | --- | --- |
| Each steering joint | `position` | `position`, `status_word`, `mode_of_operation_display` |
| Each drive joint | `velocity` | `position`, `velocity`, `status_word`, `mode_of_operation_display` |
| Each external steering encoder | none | `position`, `feedback_age_ms` |
| `ethercat_domain` | none | `process_data_age_ms` |

All unit conversions, encoder gearing, signs and static offsets belong to the
hardware adapter/calibration. Steering joint position is the **motor-derived
estimate in output-axis radians**. External encoder position is the separately
measured output-axis angle in the same calibrated continuous coordinate system.
Neither state overwrites the other. Drive position and velocity are wheel radians
and radians/second. The controller uses wheel radius to obtain metres/metres per second.

Steering must report mode 8 and drives mode 9. All eight axes must report Operation
Enabled. The controller claims no `control_word`; `enable_manager` retains motor
enable/disable/reset ownership. A shared master does not require a second transport owned
by this package.

The external encoders are mandatory observations, not an outer steering position
loop. Their angle is used for module optimization, cosine/alignment gating and
odometry. A zero chassis command holds motor position; it does not steer the motor
toward an encoder discrepancy. Invalid position feedback uses the last valid
motor position, not the previous planned target, as the available hold reference.

## Commands And Lifecycle

Endpoints (N-04 and R-OUT-02 are public contract names):

| Endpoint | Type | Meaning |
| --- | --- | --- |
| `/rt/base/cmd_vel` | `geometry_msgs/msg/Twist` | Planar chassis velocity (N-04) |
| `/rt/base/odom` | `nav_msgs/msg/Odometry` | Measured motion, published at 50 Hz (R-OUT-02) |
| `/rt/base/terminal_rotation_request` | `std_msgs/msg/Bool` | Navigation intent with 300 ms local monotonic lease |
| `/rt/base/terminal_rotation_active` | `std_msgs/msg/Bool` | Actual admitted rotation state, 50 Hz |
| `/rt/base/execution_state` | `std_msgs/msg/Float64MultiArray` | Internal execution snapshot, v1 / 91 fields, 100 Hz |
| `/rt_control/chassis/execution_state` | `std_msgs/msg/Float64MultiArray` | Explicitly requested same-snapshot compatibility endpoint |
| `/rt_control/chassis/joint_states` | `sensor_msgs/msg/JointState` | Normalized physical-module feedback, 100 Hz; not URDF joint state |
| `~/imu` (optional) | `sensor_msgs/msg/Imu` | Already aligned, configured base-frame IMU |
| `~/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Controller execution state |

No odometry TF, global joint-state publisher or enable/reset/zero service is created.

Rotation admission requires a fresh zero velocity command, healthy enabled feedback,
all measured wheel speeds <= `rotation_stop_speed` (0.01 m/s), and zero drive output
continuously for `rotation_stop_hold` (0.05 s). Only admitted pure rotation uses
`max_rotation_speed` / `max_rotation_acceleration` (1.5 rad/s / 1.5 rad/s²).
Translation, false/expired intent, stale command, invalid feedback, faults and
deactivation revoke authorization. Every activation needs a newly received request.

Application schema authority is `robot_interfaces/contract/navigation-execution-v1.md`
([correction #339](https://github.com/SevenovaHangzhou/robot_driver/issues/339)). The
91-field wire format follows the published FollowMPPI v3.0.4 consumer: 27 header
fields and four 16-field modules, each with an explicit physical module ID. The
undeployed 31+4×15 proposal is withdrawn; never publish both layouts on the same
topic. Final steering goals and limited references are distinct; global translation
branch, per-module holding and effective gate/release/hysteresis restore prediction state;
execution wheel speeds are m/s. Normalized JointState uses neutral interleaved
`module_N_steering` / `module_N_wheel` names, steering heading θ, wheel rad/s, and
NaN for unavailable observations. Do not feed it to robot_state_publisher. Module
order is the physical wiring order, not a guessed wheel quadrant or model suffix.
No model, mapping, motor direction, calibration, existing wheel observations or
odometry interface changes are included. Publish disabled snapshots while configured;
consumers must also apply freshness checks. Interface review and coordinated release
must precede downstream SHA pinning and navigation deployment.

Steering velocity is an observation derived only from fresh calibrated encoder
samples, not a reference trajectory or a repeated ROS publication. The current
CANopen interface exposes receive age rather than a device sequence; a strict age
fall at the controller cycle identifies a newly received sample. At least two valid
samples are needed. Missing feedback, invalid time and lifecycle reset invalidate
the history, leaving NaN until a new pair exists. This is host receive timing, not
a claim of hardware-synchronized sampling. Verify timing and stopping detection on
the target before deployment; never replace unknown rates with zero.

Command freshness follows N-04: at most 500 ms since local receipt of Twist,
with no fabricated message timestamp or frame. Non-finite/non-planar commands
stop drive output. Linear/angular/wheel limits and wheel acceleration are bounded
by explicit parameters. Each wheel evaluates the positive-speed and reversed-speed
equivalent angle inside its calibrated mechanical interval. A pure translation uses
one feasible aggregate branch for all four wheels when possible. Target interpolation
is linear inside the interval, so `+179 deg -> -179 deg` is never treated as a two-degree
cross-limit move. There is no continuous-joint mode or lower-layer branch reselection.

`steering_min/max` are per-wheel physical endpoints. `steering_limit_margin` shrinks
the commandable target interval, while `steering_limit_tolerance` only admits small
measurement uncertainty outside the physical endpoint before clamping the planning
observation back into the safe interval. It never expands a command target. All four
safe intervals must span at least 180 degrees and no physical interval may exceed
360 degrees. These values and `steering_angle_deadband` remain calibration outputs.

Any invalid/stale required feedback, mode/state mismatch or excessive difference
between motor-derived and measured steering angles gates all drive commands to
zero. Steering holds the available valid motor-position reference. This is a
software command policy, not proof of braking distance or physical stopping.
There is no automatic encoder-source substitution, NMT recovery or re-enable.
Recovery requires valid feedback and a newly received command; an old command
cannot resume after feedback failure or controller reactivation.

Configuration and activation perform allocation and ROS entity setup; they must
be scheduled in the supervised no-motion startup/switching phase. `update()` uses
fixed arrays and bounded computation. DDS callbacks communicate through fixed-size
realtime buffers; odometry publication uses the standard realtime publisher and
diagnostics run outside update. Target-host timing and lifecycle jitter need HIL validation.

`slip_residual_threshold` is a positive wheel-vector residual in m/s and must be
derived from recorded healthy and induced-slip data. A rejected wheel does not
accumulate a deferred position correction when it recovers. Residual checking
cannot detect common-mode wheel error that remains exactly consistent with a
different rigid-body chassis velocity; an independent IMU or external pose source
is still required to observe that failure mode. `slip_covariance_scale` must be at
least one and is multiplied with the existing IMU-fallback and missing-module scales.

## Remaining Hardware Integration

The CANopen
steering-encoder provider likewise still needs its actual EDS/node/interface configuration.
CANopen SYNC is specified at 4000 us, with one synchronous TPDO response per encoder per
SYNC. The controller does not emit SYNC or synthesize fresh encoder feedback. Device
support, bus load, feedback age and phase relative to EtherCAT DC remain unverified, and
the allowed discrepancy must account for measured timing skew.

Actual robot joint names, calibrated geometry/scales/limits, ring topology and
scope-specific controller lifecycle composition remain prerequisites. The
alfa_v3 module launch stays static-only; installing this package does not enable
the draft physical profiles or alter the old-machine launch.

`calibration_verified` defaults to false, other commissioning values have no
usable implicit defaults, and the draft template contains TBD values. Do not
use the synthetic tests or URDF fixture as a production configuration. An optional
IMU requires an explicit aligned frame and timeout/norm/jump-validation parameters.

## Verification

In an isolated workspace with the project's pinned dependencies available:

```bash
colcon build --packages-up-to ctrl_swerve --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select ctrl_swerve
colcon test-result --verbose
```

For offline integration with the navigation handoff, configure with
`-DFOLLOW_MPPI_REFERENCE_DIR=/path/to/driver_handoff_20261124/reference_code`.
This builds the supplied real decoder and production prediction sources outside
the repository, and enables consumer/stop checks, source-lock verification and
stepwise replay. The default package tests do not establish cross-repository
compatibility without this option. Keep the reference bundle immutable and record
its source lock with the test evidence; do not vendor a second navigation tree.

`SWERVE_ENABLE_COVERAGE=ON` instruments the two package libraries with GCC coverage.
Tests use synthetic geometry and in-memory or GenericSystem hardware and cover the
math, control and lifecycle behavior. They provide no device evidence.
