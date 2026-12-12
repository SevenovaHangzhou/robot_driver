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
admission or session timing. The message changes below require a coordinated
interface upgrade for this source candidate.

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

Build Motion, the Rolling sender and RT-Control against the same updated public
interface, then switch them together. Old fixed-14 and bounded-256 binaries are
incompatible with this candidate.
The local candidate pins the matching public-interface commit in deps.repos and
src/interfaces/source-lock.yaml. Publish that interface commit before downstream
consumers fetch this driver revision; all consumers must upgrade or roll back together.

This candidate targets Alfa_V3-Advantech-01 / advantech_full. Old 14-axis bench
Rolling configurations cannot configure this fixed-15 controller; their JTC paths
are unchanged. The message point sequence is unbounded. Admission and queue
capacities are configured separately. The Advantech source has `buffer_capacity=0`, disabling the optional source point-count
limit; the receiving queue and ready queue have independent budgets below.

## Local controlled stop policy

The executor uses the main branch's jerk-limited `StopTrajectory` from the current
commanded q/v/a. The 14 arm axes share their longest stopping duration; the lift
stops independently. `stop_deceleration`, `stop_jerk` and `stop_groups` come from
the composed policy. The former constant-deceleration duration-rounding helper
and admission-time stopping proof are superseded by this implementation.

Admission still checks continuous q/v/a limits and splicing, but does not reject
an entire window because one future point could not stop. During non-final
playback RT checks whether stopping from the next commanded point would leave
the configured position margin; it stops from the current point and reports
`STOP_POSITION_GUARD` if so. A non-final source also stops when the remaining
source horizon after the next step is below `low_water_guard_ms` (2 ms in the
Advantech policy). Equality is allowed. The asynchronous ready-queue guard is a
separate 4 ms resource/production guard. Neither requires the entire braking
trajectory to be present in the source queue.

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

The default source evaluates the original cubic with a monotonic segment cursor
and binary knot lookup when the requested time crosses knots.
`RollingSampleSource` replaces it with a bounded, non-blocking `noexcept` function
pointer and context. A provider must return q/v/a at the requested timestamp and generation,
including its preserved prefix. The optional source below implements budgeted
queue prefill; the default source uses direct evaluation.
A source failure brakes from the last valid desired state. A queue adapter can
request `kLowWater` before its ready horizon becomes insufficient.

Execution preserves arbitrary nanosecond boundaries, future starts, final/non-final
replacement, steady-clock update timeout, actual-period progress, nominal-period
braking after a clock anomaly, and first-stop-reason retention. Final completion
means the reference reached its zero-velocity endpoint; it is not measured goal
convergence. Braking reuses the synchronous `StopTrajectory` and its model envelope;
it preserves q/v/a and applies the configured jerk bound. Deactivation preserves the last
command and is not a controlled stop.

`test_rolling_execution` covers these behaviors, stale publication/live commit
fences, provider failure, exact takeover boundaries, coherent concurrent state
publication and allocation-free running/braking. It is a T0 package test, not a
hardware or simulation acceptance result.

## Optional budgeted queue source

`queued_source_enabled=false` preserves the existing direct source and needs no
additional artifact parameters. An opt-in artifact can enable the receiving ring,
budgeted polynomial-window producer and ready ring. Both sources use the same
public topics and admission semantics; this candidate changes `points` from a
bounded to an unbounded sequence in the public interface repository.

All counts and timing below must be supplied explicitly when enabled. They are
resource budgets, not inferred hardware or motion limits.

| Parameter | Meaning |
| --- | --- |
| `queued_source_async` | `true`: the permanent worker produces windows; `false`: `update` produces them with the same budget. |
| `queued_source_capacity` | Requested windows per version; allocated in blocks of 8192 outside RT. |
| `queued_source_high_water` | Maximum ready windows retained by one version. |
| `queued_source_samples_per_cycle` | N: maximum all-axis windows published per producer cycle. |
| `queued_source_work_units_per_cycle` | B: bounded operation credits for segment lookup, window publication and retirement; **not nanoseconds**. |
| `queued_source_worker_period_us` | Worker polling period. The worker also handles admission in synchronous mode. |
| `queued_source_ready_guard_ms` | Ready-horizon guard; at least the configured maximum controller period. |
| `queued_source_input_point_capacity` | Total queued input trajectory points, not message count; at least 2. |

The Advantech candidate sets the receiving point budget to **65536** and the
ready-window capacity/high-water mark to **8192**. The receiving ring retains
message ownership without another q/v payload copy and counts each message
against the remaining point budget. At least two points per batch bound the
preallocated descriptor ring to half that budget. Popping a batch releases its
queue credits; the worker then owns that in-flight batch. Neither budget is a
limit on the cumulative length of a replenished motion.

A batch larger than the receiving point capacity cannot be enqueued and is
rejected before preparation. A positive `buffer_capacity` can additionally cap
the accepted source including its retained prefix; zero disables only that
optional count check. Allocation, curve validity, the 600 ms configured source
horizon, replacement deadlines and production throughput remain admission and
execution constraints. An unbounded wire sequence does not remove these checks.
`RollingJointControlState` does not advertise these resource budgets; senders
must use the jointly deployed configuration.

The callback enqueues a message and returns. The non-RT worker prepares the new
source, fills enough windows to cover the current execution time plus the ready
guard and maximum period, then rechecks both the absolute replacement deadline
and the live `RollingBuffer` commit fence. Only a successful commit updates
`last_sequence`/`last_result` to ACCEPTED. Producers must match that sequence;
the previous ACCEPTED state does not acknowledge a queued request. A preparation,
capacity, deadline or commit rejection leaves the accepted source running.

Each ready entry covers at most 1 ms and never crosses an original cubic knot.
It references the immutable original prepared polynomial coefficients. RT evaluates
those coefficients at the actual requested timestamp, including non-grid replacement
and final times; it does not linearly blend cached samples. Producer work has
one owner: the worker in async mode, or RT in sync mode. Four version slots
retain the active and latest accepted sources while a candidate is prepared.
Retired storage is freed by non-RT only after RT and producer acknowledgements.
Several updates before first playback still build on the latest accepted prefix.

The source horizon and ready horizon are independent. The original source
watermark and update timeout retain their Rolling semantics. A ready-horizon
shortage in a non-final stream requests the same independent bounded
`StopTrajectory` with BUFFER_END; a final source's ready shortage and a
worker/source failure request INTERNAL, preserving the public stop-reason
definitions. Braking does not need further queue
entries. A fully prepared final source can run to its exact endpoint even when
the remaining duration is shorter than the ready guard.

Receiving-ring overflow discards unacknowledged pending input, reports the newest
overflowing request as NOT_ACCEPTING (`queued_input_overflow`), and retains the
previously accepted trajectory. Send a fresh sequence after observing the result.
This avoids acknowledging a trajectory that was never committed. The permanent
worker is created during configure; deactivate requests retirement without
joining it. Cleanup, error, shutdown and destruction stop and join it outside RT.

Epoch and receive-sequence freshness are checked before any capacity accounting or
overflow cleanup. The receive sequence includes rejected requests but is separate
from the worker's FIFO admission sequence, so an immediate size rejection cannot
invalidate earlier queued input. Wrong-epoch and stale-sequence requests leave both
the input ring and a prefilling candidate intact. Reactivation resets both sequence
floors during non-RT lifecycle synchronization.

The package tests exercise both scheduling modes, prefill acknowledgement,
arbitrary-time final/replacement, multiple prestart windows, final/non-final
transitions, deadline and live-fence rejection, ready starvation, bounded input
overflow, lifecycle cleanup and allocation-free update/braking. The source tests
also cover repeated version retirement with separate producer and RT owners.

## Framework migration provenance

The pure interpolation and pipeline libraries were taken from `d9c8f19d`;
`RollingExecution` and the optional queue adapter were taken from `88676d28`,
then integrated with fixed-15/lift travel and main's local jerk-limited stopping policy.
This does not add the separate receiver ROS node, dynamics constraints or the
Whole-trajectory controller from the other historical versions.

Trajectory vectors are allocated, copied and reclaimed by the non-RT admission
owner. RT only borrows immutable snapshot slots and ready polynomial windows;
its retirement/discard budget depends on ready-ring capacity rather than source
point count. Prefill and a fresh commit fence must succeed before ACCEPTED.
The package tests cover dense input above 2000 points in all three source modes,
point-count queue saturation/wrap, and the existing lift/braking regressions.
