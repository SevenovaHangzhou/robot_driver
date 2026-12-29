"""Manual driving of a trajectory-mode chassis (contract/swerve-trajectory.md).

The chassis accepts complete trajectories, not velocities. While the operator holds the stick this
module keeps a short window of the planned motion authorized and renews it; without renewal (web
stopped, link lost) the chassis brakes by itself at the end of the window. Releasing the stick
sends STOP. Limits and stopping reserve are planned by ctrl_swerve through a C library.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import ctypes
from dataclasses import dataclass
import math
import threading

# Handoff start after the planning request; the chassis needs 0.2 s of it, planning up to 0.1 s.
LEAD_S = 0.35
# Authorized motion after a handoff. Renewal is every RENEW_S, so one lost cycle is harmless.
HORIZON_S = 0.6
RENEW_S = 0.2
STATE_MAX_AGE_S = 0.2
RECEIPT_TIMEOUT_S = 0.3
STOP_REPEAT_S = 0.1
SEND_MARGIN_S = 0.02

READY, NEEDS_STOP, FAILED = 0, 1, 2
TRACK, STOPPING, HOLDING, FAULT = 1, 2, 3, 4
REJECTED, CANCELED = 5, 6

REASONS = {
    1: "会话已更换",
    2: "停车周期已更换",
    3: "指令序号无效",
    4: "底盘未就绪",
    5: "上一条指令处理中",
    6: "底盘配置无效",
    7: "时钟未确认",
    8: "时钟跳变",
    9: "指令到达太晚",
    10: "指令过期",
    11: "轨迹已更换",
    12: "轨迹无效",
    13: "轨迹不连续",
    14: "超出限值",
    15: "停车余量不足",
    16: "收到停止指令",
    17: "续期中断，已自动停车",
    18: "底盘未使能",
    19: "底盘故障",
    21: "底盘未停稳",
    22: "限值版本不一致",
    23: "超出运动包络",
    24: "指令提前量不足",
    25: "指令到达太晚",
    26: "轨迹段过多",
    27: "指令提前量过大",
}
STOP_RESERVE = 15
STOP_REQUESTED = 16

_D = ctypes.c_double


class Configuration(ctypes.Structure):
    _fields_ = [
        ("module_x", _D * 4),
        ("module_y", _D * 4),
        ("steering_min", _D * 4),
        ("steering_max", _D * 4),
        ("steering_rate", _D * 4),
        ("steering_acceleration", _D * 4),
        ("steering_jerk", _D * 4),
        ("wheel_speed", _D * 4),
        ("wheel_acceleration", _D * 4),
        ("steering_braking_acceleration", _D * 4),
        ("steering_braking_jerk", _D * 4),
        ("linear_speed", _D),
        ("angular_speed", _D),
        ("linear_acceleration", _D),
        ("angular_acceleration", _D),
        ("equivalent_jerk", _D),
        ("linear_deceleration", _D),
        ("braking_jerk", _D),
        ("centripetal_acceleration", _D),
    ]


class Segment(ctypes.Structure):
    _fields_ = [
        ("kind", ctypes.c_uint8),
        ("duration_s", _D),
        ("vx", _D * 6),
        ("vy", _D * 6),
        ("omega", _D * 6),
        ("steering_angle", _D * 4),
        ("steering_rate", _D * 4),
        ("steering_acceleration", _D * 4),
        ("steering_coefficients", _D * 24),
        ("steering_min_angle", _D * 4),
        ("steering_max_angle", _D * 4),
        ("steering_derivative_bounds", _D * 12),
        ("wheel_derivative_bounds", _D * 8),
        ("planar", _D * 3),
        ("angular", _D * 3),
        ("equivalent", _D * 3),
        ("centripetal", _D),
    ]


class Request(ctypes.Structure):
    _fields_ = [("count", ctypes.c_uint32), ("track_end_s", _D), ("segments", Segment * 16)]


def load_library():
    from ament_index_python.packages import get_package_prefix

    prefix = get_package_prefix("integ_operator_web")
    lib = ctypes.CDLL(f"{prefix}/lib/libinteg_operator_web_teleop.so")
    lib.teleop_create.restype = ctypes.c_void_p
    lib.teleop_create.argtypes = [ctypes.POINTER(Configuration)]
    lib.teleop_destroy.restype = None
    lib.teleop_destroy.argtypes = [ctypes.c_void_p]
    lib.teleop_start.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_D),
        ctypes.POINTER(_D),
        _D,
        ctypes.POINTER(Request),
    ]
    lib.teleop_continue.argtypes = [
        ctypes.c_void_p,
        _D,
        ctypes.POINTER(_D),
        ctypes.c_int,
        _D,
        ctypes.POINTER(Request),
    ]
    lib.teleop_commit.restype = None
    lib.teleop_commit.argtypes = [ctypes.c_void_p]
    lib.teleop_handoff.restype = _D
    lib.teleop_handoff.argtypes = [ctypes.c_void_p, _D]
    return lib


class Planner:
    """ctypes owner of one planner; calls must not overlap."""

    def __init__(self, configuration, lib=None):
        """Copy the limits of a SwerveTrajectoryConfiguration message."""
        self._lib = lib or load_library()
        c = configuration
        plain = Configuration(
            *(
                (_D * 4)(*values)
                for values in (
                    c.module_x,
                    c.module_y,
                    c.steering_min,
                    c.steering_max,
                    c.max_steering_rate,
                    c.max_steering_acceleration,
                    c.max_steering_jerk,
                    c.max_wheel_speed,
                    c.max_wheel_acceleration,
                    c.max_steering_braking_acceleration,
                    c.max_steering_braking_jerk,
                )
            ),
            c.max_linear_speed,
            c.max_angular_speed,
            c.max_linear_acceleration,
            c.max_angular_acceleration,
            c.max_equivalent_jerk,
            c.max_linear_deceleration,
            c.max_braking_jerk,
            c.max_centripetal_acceleration,
        )
        self._handle = self._lib.teleop_create(ctypes.byref(plain))
        if not self._handle:
            raise ValueError("chassis trajectory limits are unusable")

    def __del__(self):
        if getattr(self, "_handle", None):
            self._lib.teleop_destroy(self._handle)
            self._handle = None

    def start(self, steering_angle, target):
        request = Request()
        status = self._lib.teleop_start(
            self._handle,
            (_D * 4)(*steering_angle),
            (_D * 3)(*target),
            HORIZON_S,
            ctypes.byref(request),
        )
        return status, request

    def handoff(self, at_s):
        return self._lib.teleop_handoff(self._handle, at_s)

    def resume(self, at_s, target, allow_change):
        request = Request()
        status = self._lib.teleop_continue(
            self._handle,
            at_s,
            (_D * 3)(*target),
            int(allow_change),
            HORIZON_S,
            ctypes.byref(request),
        )
        return status, request

    def commit(self):
        self._lib.teleop_commit(self._handle)


@dataclass(frozen=True)
class Replace:
    """What the ROS side turns into a REPLACE command."""

    session: bytes
    epoch: int
    sequence: int
    base_revision: int
    limits_version: int
    replace_from_ns: int
    request: object


@dataclass(frozen=True)
class Stop:
    session: bytes
    epoch: int
    sequence: int


@dataclass(frozen=True)
class _Job:
    key: tuple  # session and epoch the plan belongs to
    base_revision: int
    start: bool
    future: object


def _nonzero(target):
    return any(value != 0.0 for value in target)


class TrajectoryTeleop:
    """Protocol state of the web as the single trajectory sender. No ROS types besides messages."""

    def __init__(self, send, *, planner=Planner, executor=None):
        """``send`` publishes a Replace or Stop and returns False when nobody can receive it."""
        self._send = send
        self._make_planner = planner
        self._executor = executor or ThreadPoolExecutor(1, thread_name_prefix="chassis-plan")
        self._lock = threading.RLock()
        self._state = None
        self._state_at = -math.inf
        self._configuration = None
        self._planner = None
        self._planner_key = None
        self.note = ""
        self._key = None
        self._forget()

    def _forget(self):
        self._sent = 0  # highest sequence sent in this session and epoch
        self._sent_at = -math.inf
        self._stop_at = -math.inf
        self._job = None
        self._pending = None  # (Replace, start, sent at)
        self._revision = 0  # installed revision that this web planned
        self._origin_ns = 0
        self._allow_change = True

    # ------------------------------------------------------------------ inputs
    def on_configuration(self, message):
        with self._lock:
            self._configuration = message

    def on_state(self, message, now):
        with self._lock:
            previous, self._state, self._state_at = self._state, message, now
            key = (bytes(message.activation_session.uuid), message.epoch)
            if key != self._key:
                driving = self._revision != 0 and not self._stopping
                same_session = self._key is not None and key[0] == self._key[0]
                self._key = key
                self._forget()
                if driving and same_session:
                    # The chassis ended our motion on its own. Do not start again by itself.
                    reason = REASONS.get(message.stop_reason, "底盘自动停车")
                    if message.stop_reason == STOP_REQUESTED:  # not ours: we were driving
                        reason = "其他程序（如导航）叫停了底盘"
                    self._block(reason)
                elif previous is not None and not same_session:
                    self._blocked = False
                    self._stopping = False
            self._receipt(message)

    _blocked = False  # the operator must return the stick to neutral first
    _stopping = False  # STOP is repeated until the chassis leaves TRACK

    def _block(self, reason):
        self._blocked = True
        self.note = f"{reason}；请松开摇杆后重试"

    def _receipt(self, m):
        if self._pending is None:
            return
        command, start, _ = self._pending
        if m.timeline_revision == command.sequence:
            self._planner.commit()
            self._revision = command.sequence
            self._origin_ns = command.replace_from_ns
            self._allow_change = True
            self._pending = None
            self.note = ""
        elif (
            m.last_sequence == command.sequence
            and m.last_command_epoch == command.epoch
            and bytes(m.last_command_session.uuid) == command.session
            and m.last_result in (REJECTED, CANCELED)
        ):
            self._pending = None
            reason = REASONS.get(m.reason, f"原因 {m.reason}")
            if start:
                self._block(f"底盘拒绝轨迹：{reason}")
            elif self._allow_change:
                self._allow_change = False  # keep the installed motion, renew it unchanged
            else:
                self.request_stop()
                self._block(f"底盘拒绝续期：{reason}")

    # ------------------------------------------------------------------ outputs
    def request_stop(self):
        """Stop as soon as the chassis is known to track; repeated until it does."""
        with self._lock:
            self._stopping = True
            self._job = None
            self._pending = None

    @property
    def stopping(self):
        return self._stopping

    def reference_twist(self, now):
        with self._lock:
            state = self._state
            if state is None or now - self._state_at > STATE_MAX_AGE_S or not state.reference_valid:
                return None
            return tuple(float(value) for value in state.body_twist)

    def moving(self):
        state = self._state
        return state is not None and (
            state.phase in (TRACK, STOPPING) or state.timeline_revision != 0
        )

    def tick(self, target, now, ros_now_ns):
        """Advance once; ``target`` is the operator's (vx, vy, wz), zero when the stick is free."""
        with self._lock:
            if not _nonzero(target):
                if self._blocked:
                    self._blocked = False
                    self.note = ""
                if self.moving() or self._job or self._pending:
                    self.request_stop()
            state = self._state
            if state is None or now - self._state_at > STATE_MAX_AGE_S:
                if _nonzero(target):
                    self.note = "等待底盘轨迹状态"
                self._job = None
                return
            if self._stopping:
                self._send_stop(state, now)
                return
            if not _nonzero(target) or self._blocked:
                return
            self._drive(state, target, now, ros_now_ns)

    def _send_stop(self, state, now):
        if state.phase in (STOPPING, FAULT) or state.timeline_revision == 0:
            self._stopping = False
            return
        if now - self._stop_at < STOP_REPEAT_S:
            return
        if self._send(Stop(self._key[0], self._key[1], self._next_sequence(state))) is not False:
            self._sent += 1
            self._stop_at = now

    def _next_sequence(self, state):
        self._sent = max(self._sent, state.last_consumed_sequence)
        return self._sent + 1

    def _drive(self, state, target, now, ros_now_ns):
        if state.phase == FAULT:
            self._block("底盘轨迹控制器故障")
            return
        if state.phase == STOPPING:
            return
        if state.timeline_revision != self._revision and self._pending is None:
            # Motion planned by somebody else: end it, then start from rest.
            self.request_stop()
            return
        if self._pending is not None:
            if now - self._pending[2] > RECEIPT_TIMEOUT_S:
                self.request_stop()
                self._block("底盘没有回应轨迹指令")
            return
        if self._job is not None:
            if self._job.future.done():
                self._publish(state, now, ros_now_ns)
            return
        start = self._revision == 0
        if start:
            if not (state.command_ready and state.reference_valid and state.measured_stopped):
                self.note = "等待底盘停稳并就绪"
                return
        elif now - self._sent_at < RENEW_S:
            return
        if not self._ready_planner(state):
            self.note = "等待底盘轨迹配置"
            return
        self._plan(state, target, ros_now_ns, start)

    def _ready_planner(self, state):
        c = self._configuration
        if (
            c is None
            or not state.configuration_valid
            or bytes(c.activation_session.uuid) != self._key[0]
            or c.configuration_id != state.configuration_id
            or c.limits_version != state.limits_version
        ):
            return False
        key = (self._key[0], c.configuration_id)
        if self._planner_key != key:
            try:
                self._planner = self._make_planner(c.configuration)
            except (OSError, ValueError) as exc:
                self._block(f"无法规划轨迹：{exc}")
                return False
            self._planner_key = key
        return True

    def _plan(self, state, target, ros_now_ns, start):
        planner, origin = self._planner, self._origin_ns
        angles, allow_change = tuple(state.steering_angle), self._allow_change
        begin = ros_now_ns + round(LEAD_S * 1e9)

        def work():
            if start:
                status, request = planner.start(angles, target)
                return status, request, begin
            at = planner.handoff((begin - origin) * 1e-9)
            begin_ns = origin + math.ceil(at * 1e9)
            status, request = planner.resume((begin_ns - origin) * 1e-9, target, allow_change)
            return status, request, begin_ns

        self._job = _Job(self._key, self._revision, start, self._executor.submit(work))

    def _publish(self, state, now, ros_now_ns):
        job, self._job = self._job, None
        if job.key != self._key or job.base_revision != self._revision:
            return
        status, request, begin_ns = job.future.result()
        if status != READY:
            if job.start:
                self._block("该方向无法规划")
            else:
                self.request_stop()  # a new direction starts from rest afterwards
                if status == FAILED:
                    self._block("无法继续当前运动")
            return
        lead = self._configuration.configuration.minimum_lead_s + SEND_MARGIN_S
        if (begin_ns - ros_now_ns) * 1e-9 < lead:
            return  # planned too slowly; plan again from the present
        command = Replace(
            self._key[0],
            self._key[1],
            self._next_sequence(state),
            self._revision,
            state.limits_version,
            begin_ns,
            request,
        )
        if self._send(command) is False:
            self.note = "底盘轨迹接口未连接"
            return
        self._sent += 1
        self._sent_at = now
        self._pending = (command, job.start, now)
