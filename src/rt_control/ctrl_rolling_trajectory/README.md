# Rolling stationary command readback

The RT-domain operator adapter uses `/<discovered-controller>/query_state`
(`control_msgs/srv/QueryTrajectoryState`) before the first Rolling window.
Controller discovery supplies the name; it is not machine-specific.

- The request time must be zero. It queries the current stationary command, with
  positions in rad and velocity/acceleration in rad/s and rad/s². It does not
  predict future states.
- Success returns all axes in the configured `joints` order and the coherent RT
  desired position, with zero velocity and acceleration. It never substitutes
  measured encoder positions.
- Inactive, moving, stopping, stale-feedback, inconsistent-snapshot and nonzero
  time requests return `success=false` and empty arrays. Empty priming after a
  rejected first batch becomes queryable once its RT epoch is visible.
- This is a read-only non-RT callback. It does not start a session, consume a
  sequence number, switch modes, enable drives, or alter the RT update path.

The primary operator reserves the existing shared arm authority and mode while
querying. Its 200 ms query timeout is a client transport deadline, not a hardware
limit. It checks fresh HOLDING epoch/sequence/result/stop-reason identity before
and after the query and again before first publication. Query failure does not
fall back to measured positions. The first point must equal the returned command
at zero velocity; the first cubic segment must satisfy the configured acceleration
limit. The planner retains full-curve q/v/a and collision validation and the
controller retains final authority over trajectory admission.

Deploy the controller plugin and primary adapter together, then restart the
control runtime to load the plugin. The updated gateway prefers the primary's
`hold_reference.positions`; its previous completed-target cache remains compatible
with the previous primary during staged upgrades. No public Rolling message schema,
dynamic limit, tolerance, point capacity or running-session timing changes.


## Non-realtime rejection evidence

`~/rejection` publishes a standard `diagnostic_msgs/DiagnosticArray` only when
a batch is rejected. The reliable, transient-local, depth-one report identifies
the batch epoch, sequence and public result. Dynamic-limit and stopping-viability
failures from buffer admission also identify the joint, batch-relative segment,
session-relative interval in nanoseconds, quantity, value and configured limit.
Other failures carry no guessed numerical explanation. Consumers must match
epoch, sequence and result to the public Rolling state and validate joint order.

The optional `BufferRejection` output does not change admission decisions or the
accepted image. Formatting and publishing occur in the serialized non-RT batch
callback, after releasing the initial-handoff gate. The RT update path and public
Rolling schemas are unchanged. This topic provides diagnostics, not command
admission, execution acknowledgement or a motion transport.

## Fixed 15-axis Rolling input

Every point has exactly 15 positions and 15 velocities: right_joint1..7,
left_joint1..7, then updown. Arm values use rad and rad/s; updown uses m and m/s.
The public RollingJointPoint message uses float64[15] arrays. All axes must be
explicitly included, including stationary axes. There is no 14-axis compatibility,
axis omission, or automatic lift padding.

The controller, buffer, interpolation, limits and controlled stop share the same
fixed axis count. The main execution path and session ownership remain unchanged.
The compiler checks that the public point arrays have exactly 15 elements.

The Advantech profile binds all 15 position interfaces. Mixed-unit limits require
position_margins with 15 native-unit values; scalar position_margin is rejected.
The lift uses the model's nominal range without an additional position margin,
with 0.002 m takeover tolerance, 0.04 m splice position tolerance and 0.004 m/s
splice velocity tolerance. Its physical hard-stop clearance is outside that range.
Full-curve position, velocity, acceleration and stopping-viability checks remain
active. Existing main machine facts supply the limits; no new measurement is claimed.

Build Motion, the Rolling sender and RT-Control against the same updated public
interface, then switch them together. Old fixed-14 binaries are incompatible.
The local candidate pins the matching public-interface commit in deps.repos and
src/interfaces/source-lock.yaml. Publish that interface commit before downstream
consumers fetch this driver revision; all consumers must upgrade or roll back together.

This candidate targets Alfa_V3-Advantech-01 / advantech_full. Old 14-axis bench
Rolling configurations cannot configure this fixed-15 controller; their JTC paths
are unchanged. The input window remains bounded to 256 points (configured cache 64).

## Controlled stop duration rounding

Admission, the stopping-horizon budget and actual braking share the same
upward-rounded `speed / deceleration` duration. If reversing a rounded division
would exceed the acceleration limit by one representable value, the duration
advances to the next representable value. The acceleration limit stays strict.
This prevents a valid moving state from failing to enter STOPPING while the
published stop reason has already changed.

A non-final window must retain more than the current synchronous stopping time
plus the configured scheduling guards. `STOP_BUFFER_END` can therefore occur
before the last buffered point. Replenishment frequency alone does not guarantee
continuity: the sender must provide sufficient future trajectory as well.

Admission, real-time braking and horizon estimation use the same outward bound;
zero velocity still holds immediately. Position and deceleration checks remain strict.
