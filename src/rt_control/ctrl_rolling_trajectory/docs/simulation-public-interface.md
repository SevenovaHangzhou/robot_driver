# Simulation through the public Rolling interface

The driver simulation entry point supplies the controller name discovered from
the composed artifact/controller manager. Bind Rolling's
`feedback_age_state_interface` to `simulation/feedback_age_ms`; do not create an
EtherCAT-named substitute for the simulator's feedback.

After the existing enable manager reports enabled and stationary, request
`robot_rt_control_interfaces/srv/SetJointControlMode` on the composed arms mode
service (`/rt/arms/set_control_mode` in the current naming contract). Its request
field is `target_mode.value = JointControlMode.ROLLING_READY`, not a string mode.
Require both `response.accepted` and the returned `response.mode.value`.

Use the exported QoS helpers; the command channel is best-effort depth 1 with
100 ms lifespan, and state is reliable depth 5 with 200 ms lifespan. Wait for the
publisher to match the Rolling subscriber before the first publication. The
current activation epoch comes from `/rt/arms/rolling/state`; it is not a clock
value. Sequences strictly increase across all trajectories of that activation.

The following fragment fits into the simulation harness's bounded RPC/state
wait helpers. `call` raises on its supplied transport deadline; `wait_state`
spins the node with a deadline and returns a state received within 200 ms.
`controller_name`, `expected_joints`, `target_q`, `lead_ns` and `duration_ns` come
from the simulation scenario and artifact. The scenario validates its cubic and
limits before publishing; these variables are not hardware defaults.

```python
from rclpy.duration import Duration
from robot_interfaces_qos import rolling_command, rolling_state
from robot_motion_interfaces.msg import RollingJointPoint, RollingJointTargetBatch
from robot_rt_control_interfaces.msg import JointControlMode, RollingJointControlState
from robot_rt_control_interfaces.srv import SetJointControlMode
from control_msgs.srv import QueryTrajectoryState

publisher = node.create_publisher(
    RollingJointTargetBatch, "/rt/arms/rolling/target_batch", rolling_command()
)
subscription = node.create_subscription(
    RollingJointControlState, "/rt/arms/rolling/state", remember_state, rolling_state()
)
mode_client = node.create_client(SetJointControlMode, arms_mode_service)
query_client = node.create_client(QueryTrajectoryState, f"/{controller_name}/query_state")

request = SetJointControlMode.Request()
request.target_mode.value = JointControlMode.ROLLING_READY
response = call(mode_client, request, mode_deadline_s)
assert response.accepted and response.mode.value == JointControlMode.ROLLING_READY
before = wait_state(lambda s: s.state == s.HOLDING, state_deadline_s)
held = call(query_client, QueryTrajectoryState.Request(), query_deadline_s)  # time zero
assert held.success and list(held.name) == expected_joints
assert len(held.position) == 15 and all(v == 0.0 for v in held.velocity)
after = wait_state(lambda s: s.state == s.HOLDING, state_deadline_s)
identity = lambda s: (s.epoch, s.last_sequence, s.last_result, s.stop_reason)
assert identity(before) == identity(after)
assert publisher.get_subscription_count() > 0

batch = RollingJointTargetBatch()
batch.epoch = after.epoch
batch.sequence = after.last_sequence + 1  # one exclusive sender in this simulation
batch.replace_from = (node.get_clock().now() + Duration(nanoseconds=lead_ns)).to_msg()
first, last = RollingJointPoint(), RollingJointPoint()
first.positions, first.velocities = list(held.position), [0.0] * 15
last.time_from_start = Duration(nanoseconds=duration_ns).to_msg()
last.positions, last.velocities = list(target_q), [0.0] * 15
batch.points, batch.final = [first, last], True
publisher.publish(batch)

ack = wait_state(
    lambda s: s.epoch == batch.epoch and s.last_sequence == batch.sequence,
    acknowledgement_deadline_s,
)
assert ack.last_result == ack.ACCEPTED
done = wait_state(
    lambda s: s.epoch == batch.epoch and s.state == s.HOLDING
    and s.stop_reason == s.STOP_COMPLETED,
    completion_deadline_s,
)
```

The harness must fail promptly if the epoch changes, a stop other than NONE or
COMPLETED occurs, or the exact sequence is rejected. An ACK timeout does not
prove that the controller never accepted the batch; observe the current state
before any retry, and never reuse a consumed sequence.

For a suffix case, publish a first non-final batch and wait for its ACK. Then
choose a future absolute `replace_from`, sample the already accepted cubic there
for the replacement's first q/v, reset its first `time_from_start` to zero, and
increment the sequence. Test a fractional-millisecond splice and final duration.
Also test final-to-non-final replacement followed by update timeout. In queued
mode, insufficient prefill/deadline/fence rejects the candidate while the prior
accepted source remains active; SOURCE and READY horizons must be checked
separately when injecting starvation.

Record both public results and simulator joint-state/command traces. HOLDING +
STOP_COMPLETED proves that the reference reached its final zero-velocity point;
actual MuJoCo tracking error is a separate measurement, compared against the
scenario's explicit tolerance. Mode switching back to FJT should happen only
after the final stationary state and feedback are observed through the existing
enable-manager path.
