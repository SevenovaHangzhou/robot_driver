# Rolling stationary command readback

The RT-domain operator adapter uses `/<discovered-controller>/query_state`
(`control_msgs/srv/QueryTrajectoryState`) before the first Rolling window.
Controller discovery supplies the name; it is not machine-specific.

- The request time must be zero. It queries the current stationary command, with
  arm positions/velocities/accelerations in rad, rad/s and rad/s², and lift values
  in m, m/s and m/s². It does not predict future states.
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
with the previous primary during staged upgrades. The query itself does not alter
admission or session timing.

## Non-realtime rejection evidence

`~/rejection` publishes a standard `diagnostic_msgs/DiagnosticArray` only when
a batch is rejected. The reliable, transient-local, depth-one report identifies
the batch epoch, sequence and public result. Dynamic-limit
failures from buffer admission also identify the joint, batch-relative segment,
session-relative interval in nanoseconds, quantity, value and configured limit.
Other failures carry no guessed numerical explanation. Consumers must match
epoch, sequence and result to the public Rolling state and validate joint order.

The optional `BufferRejection` output does not change admission decisions or the
accepted image. Formatting and publishing occur in the serialized non-RT batch
callback, after releasing the initial-handoff gate. The rejection topic does not change the RT update path or public admission semantics. This topic provides diagnostics, not command
admission, execution acknowledgement or a motion transport.

## Fixed 15-axis Rolling input

Every point has exactly 15 positions and 15 velocities: right_joint1..7,
left_joint1..7, then updown. Arm values use rad and rad/s; updown uses m and m/s.
The public RollingJointPoint message uses float64[15] arrays. All axes must be
explicitly included, including stationary axes. There is no 14-axis compatibility,
axis omission, or automatic lift padding.

The controller, buffer, interpolation, limits and controlled stop share the same
fixed axis count. The extracted RollingExecution owns execution state; the ROS
adapter owns public admission identity.
The compiler checks that the public point arrays have exactly 15 elements.

The Advantech profile binds all 15 position interfaces. Mixed-unit limits require
position_margins with 15 native-unit values; scalar position_margin is rejected.
The lift uses the model's nominal range without an additional position margin,
with 0.002 m takeover tolerance, 0.04 m splice position tolerance and 0.004 m/s
splice velocity tolerance. Its physical hard-stop clearance is outside that range.
Full-curve position, velocity and acceleration checks remain
active. Existing main machine facts supply the limits; no new measurement is claimed.

## Capacity and transport

The interface pinned in `deps.repos` and `src/interfaces/source-lock.yaml` carries
at most 256 knots per batch. The Advantech policy retains up to 64 knots, including
the unconsumed prefix, with a 600 ms horizon. These are separate limits. A capacity
of zero or one is invalid. A finite larger capacity can be configured independently
of the message schema; it does not raise the wire limit.

Admission owns vector allocation and copying outside RT. RT samples immutable
snapshot slots directly. Long movements use successive acknowledged replacements;
the total duration or number of points across batches has no fixed cap.

## Local controlled stop policy

The executor uses the main branch's jerk-limited `StopTrajectory` from the current
commanded q/v/a. The 14 arm axes share their longest stopping duration; the lift
stops independently. `stop_deceleration`, `stop_jerk` and `stop_groups` come from
the composed policy. The former constant-deceleration duration-rounding helper
and admission-time stopping proof are superseded by this implementation.

Admission still checks continuous q/v/a limits and splicing, but does not reject
an entire window because one future point could not stop. During non-final
playback RT checks the next command's synchronized stop, including the velocity
peak during jerk ramp-down and the position extremum on reversal. It brakes
from the last output before crossing a limit. Position excursions report
`STOP_POSITION_GUARD`. An internal `kVelocityGuard` reports `STOP_INTERNAL`
because the pinned protocol has no separate velocity-guard code.
A non-final source also stops when the remaining
source horizon after the next step is below `low_water_guard_ms` (2 ms in the
Advantech policy). Equality is allowed. Braking is generated independently of the remaining input.

The non-final update timeout is measured from the latest accepted batch on
the steady clock, including time spent waiting for the scheduled ROS start.
Equality is valid. The first running tick acquires the snapshot at time zero;
it does not yet command the incoming cubic's acceleration. A timeout before
the first advance leaves the stationary command unchanged. Once advancing,
braking uses the last output q/v/a, including at zero-velocity reversals.
An accepted replacement refreshes the arrival time. A final batch is exempt.

## Reusable execution policy

`rolling_execution.hpp` adds the ROS-independent `RollingExecution` policy to the
exported `rolling_trajectory_core` library. `RollingTrajectoryController` delegates
its runtime state, sampling and braking to this policy; its public topics, query,
diagnostics and `RollingBuffer` admission remain in the ROS adapter. The policy
returns `JointPoint` and never writes a command interface. A shared controller can
therefore remain the only hardware writer while selecting whole-trajectory or
Rolling execution. The old duplicated runtime strategy has been removed.

The adapter calls `configure` with explicit model and jerk-limited stop limits and a low-water guard, then
`activate` with the persisted stationary command, observed positions and takeover
tolerances. Activation checks every axis before changing the command. Feedback
freshness and the public epoch/sequence contract remain the adapter's responsibility.
`feedback_age_state_interface` selects the cached shared feedback-age interface.
It defaults to `ethercat_domain/process_data_age_ms` for existing artifacts;
simulation must explicitly bind `simulation/feedback_age_ms`. Empty names fail
configure, and the parameter is frozen with the other runtime configuration.

To begin a session, the serialized admission owner reserves the next publication
sequence as its floor. It hands `startSession(epoch, floor, start_ros_ns)` to the
execution owner. **A ROS callback must not call `startSession` concurrently with
`tick`.** The wrapper must transfer the request to the execution thread or preserve
the original controller's bounded initial-handoff protocol. The existing adapter
publishes the requested epoch/start/floor atomically, takes the handoff gate
without waiting in `update`, and only then resets the core on the execution thread.
Lifecycle operations also exclude execution. Starting a running or braking
session is rejected; an empty priming session can be replaced after a rejected
initial batch. Cleanup, error and shutdown release subscriptions, timers and
publishers, clear activation and preserve the last written command.
The controller retains its one empty callback group until node detachment and
reuses it after cleanup. This lets Humble's executor remove the node after its
shutdown transition without encountering an expired registered callback group.
A new session anchors only to a completed stationary command publication. If RT
has reached HOLDING but its hardware write and state publication are not yet
complete, admission returns `NOT_ACCEPTING` with diagnostic reason
`hold_not_published`; the producer can retry with a new sequence after observing
the completed HOLDING state. It never starts from the preceding cycle's command.

For each batch, the non-RT owner uses `readAdmissionContext`, `RollingBuffer::prepare`,
a fresh `readAdmissionContext`, and `RollingBuffer::commit`, then calls
`publishTrajectory`. Source images use the existing fixed-slot snapshot exchange.
In each update, the execution owner calls `tick(ros_now, steady_now, period)`,
writes `desired()` only on success, then calls `publishState` after the write.
Admission retains the live execution/generation/replacement fences while the
completed state publication lags. `readPublishedState` itself does not perform
the adapter's query-state eligibility or feedback-freshness checks.

The executor evaluates the original cubic directly at the requested timestamp,
using a monotonic cursor and binary search across knots. A failed sample brakes
from the last valid command.

Execution preserves arbitrary nanosecond boundaries, future starts, final/non-final
replacement, steady-clock update timeout, actual-period progress, nominal-period
braking after a clock anomaly, and first-stop-reason retention. Final completion
means the reference reached its zero-velocity endpoint; it is not measured goal
convergence. Braking reuses the synchronous `StopTrajectory` and its model envelope;
it preserves q/v/a and applies the configured jerk bound. Deactivation preserves the last
command and is not a controlled stop.

`test_rolling_execution` covers these behaviors, stale publication/live commit
fences, exact takeover boundaries, coherent concurrent state
publication and allocation-free running/braking. It is a T0 package test, not a
hardware or simulation acceptance result.
