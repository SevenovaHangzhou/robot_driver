"""Arm console core: admission checks, planning, execution state. No ROS imports.

The console is a FollowJointTrajectory client. It never writes drive words, never
enables on its own. Mode selection uses the shared arm reservation. Every check runs on the server;
the browser only proposes targets.
"""

from __future__ import annotations

import hashlib
import json
import math
import threading
import time
from typing import Callable, Mapping, Optional

from .console_types import (
    STATE_STALE_S,
    ConsoleError,
    Gear,
    ConsoleConfig,
    Driver,
    _Execution,
    Robot,
)
from .lease import ArmLease
from .model import ArmModel
from ..audit import CURRENT_OPERATION
from .trajectory import Limits, plan_move, stopping_points

# ELECTRI-315: operator target tolerance, not a controller or standstill tolerance.
PRISMATIC_HOLD_M = 0.1 / 1000.0


def _within_hold(origin: float, goal: float) -> bool:
    # Decimal millimetres at nonzero heights can round to either side of the boundary.
    return abs(goal - origin) <= PRISMATIC_HOLD_M + max(math.ulp(origin), math.ulp(goal))


class ArmConsole(ArmLease):
    def __init__(
        self,
        config: ConsoleConfig,
        controller: str,
        driver: Driver,
        *,
        robot_id="",
        clock: Callable[[], float] = time.monotonic,
        authority=None,
    ) -> None:
        self.robot_id = robot_id
        self.config = config
        self.controller = controller
        self._driver = driver
        self._clock = clock
        self._lock = threading.RLock()
        self.robot = Robot()
        self._vacuum_pressure: dict[str, dict] = {}
        self.model: Optional[ArmModel] = None
        self.model_error = "等待机器人模型"
        self._execution: Optional[_Execution] = None
        self._last_result = ""
        self._init_lease(authority)
        self._enable_busy = False

    # ------------------------------------------------------------------ inputs
    def set_model(self, model: ArmModel) -> None:
        with self._lock:
            if self.model is not None and self.model.joints != model.joints:
                raise ConsoleError("model_changed", "机器人模型关节已变化，请重启操作台")
            self.model = model
            self.model_error = ""

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(limit.name for limit in self.model.joints) if self.model else ()

    def update(self, **values) -> None:
        with self._lock:
            for key, value in values.items():
                setattr(self.robot, key, value)

    def update_vacuum_pressure(
        self, side: str, pressure_kpa: float, valid: bool, error: str = "", unit: str = "kPa"
    ) -> None:
        """Display-only telemetry; conversion and validity belong to the IO node."""
        if side not in ("left", "right"):
            raise ValueError("unknown vacuum sensor side")
        if unit != "kPa":
            valid, error = False, "invalid_unit"
        elif not math.isfinite(pressure_kpa):
            valid, error = False, "non_finite"
        with self._lock:
            self._vacuum_pressure[side] = {
                "pressure_kpa": pressure_kpa if valid else None,
                "valid": bool(valid),
                "error": "" if valid else (error or "invalid"),
                "received_at": self._clock(),
            }

    def _vacuum_pressure_status(self, now: float) -> dict:
        result = {}
        for side in ("left", "right"):
            sample = self._vacuum_pressure.get(side)
            error = (
                "waiting"
                if sample is None
                else ("stale" if now - sample["received_at"] > 1.0 else sample["error"])
            )
            result[side] = {
                "pressure_kpa": sample["pressure_kpa"] if not error else None,
                "valid": not bool(error),
                "error": error,
                "unit": "kPa",
            }
        return result

    # ------------------------------------------------------------------ checks
    def _fresh(self, at: float, limit: float) -> bool:
        return self._clock() - at <= limit

    def _measured(self) -> tuple[float, ...]:
        if self.model is None:
            raise ConsoleError("model_unavailable", self.model_error)
        if not self._fresh(self.robot.feedback_at, self.config.max_feedback_age):
            raise ConsoleError("feedback_stale", "关节反馈超时")
        try:
            positions = tuple(self.robot.positions[name] for name in self.joint_names)
        except KeyError as exc:
            raise ConsoleError("feedback_incomplete", f"缺少关节反馈：{exc.args[0]}") from exc
        if not all(math.isfinite(position) for position in positions):
            raise ConsoleError("feedback_invalid", "关节位置反馈无效，无法规划轨迹")
        return positions

    def _motion_ready(self, *, allow_mode_switch=False) -> Optional[str]:
        robot = self.robot
        if robot.capability is None:
            return "运行栈未声明手臂轨迹能力"
        if not self._fresh(robot.enable_at, STATE_STALE_S) or robot.enable_state != "ENABLED":
            return "手臂未使能"
        if not self._fresh(robot.controller_at, STATE_STALE_S) or not robot.controller_active:
            if not (allow_mode_switch and self.modes is not None and self.modes.can_select("jtc")):
                return f"轨迹控制器 {self.controller} 未激活"
        if self._enable_busy:
            return "正在切换使能"
        return None

    def _bounds(self, joint) -> tuple[float, float]:
        margin = self.config.prismatic_limit_margin if joint.prismatic else self.config.limit_margin
        return joint.lower + margin, joint.upper - margin

    def bounds(self) -> list[tuple[float, float]]:
        return [self._bounds(joint) for joint in self.model.joints]

    def _check_target(self, target: Mapping[str, float]) -> tuple[float, ...]:
        if self.model is None:
            raise ConsoleError("model_unavailable", self.model_error)
        if set(target) != set(self.joint_names):
            raise ConsoleError("bad_target", "目标必须包含全部受控关节")
        values = []
        for (lower, upper), joint in zip(self.bounds(), self.model.joints):
            name = joint.name
            value = target[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ConsoleError("bad_target", f"{name} 目标不是数字")
            value = float(value)
            if not math.isfinite(value) or not lower <= value <= upper:
                raise ConsoleError(
                    "target_out_of_range",
                    f"{name} 目标 {_show(joint, value)} 超出允许范围 "
                    f"[{_show(joint, lower)}, {_show(joint, upper)}]",
                )
            values.append(value)
        return tuple(values)

    def _plan_target(self, target: Mapping[str, float], gear_name: str, target_review_id=None):
        gear = self.config.gear(gear_name)
        requested = self._check_target(target)
        goal = list(requested)
        start = self._measured()
        held = {}
        for i, joint in enumerate(self.model.joints):
            if not joint.prismatic:
                continue
            # The first trajectory point must also be within the model's hard limits.
            if not joint.lower <= start[i] <= joint.upper:
                raise ConsoleError("target_out_of_range", f"{joint.name} 实测位置超出模型范围")
            if not _within_hold(start[i], goal[i]):
                continue
            # Suppressing only the limit check would still command the old target.
            lower, upper = self._bounds(joint)
            if not lower <= start[i] <= upper:
                raise ConsoleError("target_out_of_range", f"{joint.name} 实测位置超出保持范围")
            goal[i] = start[i]
            held[joint.name] = start[i]
        plan = plan_move(start, goal, self._limits(gear, start, goal))
        # Bind the dialog to operator intent and to which axes hold, not to the live position
        # used to replan at send.
        review = [self.model.source_sha256, self.joint_names, requested, sorted(held), gear.name]
        review_id = hashlib.sha256(json.dumps(review).encode()).hexdigest()
        if target_review_id is not None and target_review_id != review_id:
            raise ConsoleError(
                "target_changed", "目标、档位、模型或升降保持状态已变化，请重新预览"
            )
        return gear, plan, held, review_id

    def _limits(self, gear: Gear, start, target) -> Limits:
        """Convert per-axis limits to the common path coordinate used by plan_move."""
        deltas = [abs(goal - origin) for origin, goal in zip(start, target)]
        distance = max(deltas)
        if not distance:
            return gear.limits  # Empty profile, no axis moves.
        # Keep the existing angular group envelope. If a linear axis leads, convert
        # the angular group ceiling into path units just like the linear ceiling.
        angular_distance = max(
            (d for j, d in zip(self.model.joints, deltas) if not j.prismatic), default=0.0
        )
        velocity = acceleration = jerk = math.inf
        for joint, delta in zip(self.model.joints, deltas):
            if not delta:
                continue
            limits = gear.prismatic_limits if joint.prismatic else gear.limits
            if limits is None:
                raise ConsoleError(
                    "missing_prismatic_limits",
                    f"{joint.name} 偏差超过 {PRISMATIC_HOLD_M * 1000:g} mm，当前档未配置米制限速，"
                    "仅支持保持。请点「目标 = 当前位置」后重新设置机械臂目标。",
                )
            # q_i = start_i + direction_i * u. Never cap a lift-only move with rad/s².
            ratio = distance / (delta if joint.prismatic else angular_distance)
            speed = min(joint.velocity, limits.velocity)
            if joint.prismatic:
                # JTC also checks |Δq|/Δt with rounded positions and integer-ns timestamps.
                # Keep roundoff on the inside of the velocity bound during cruise.
                speed *= 1.0 - math.sqrt(math.ulp(1.0))
            velocity = min(velocity, speed * ratio)
            acceleration = min(acceleration, limits.acceleration * ratio)
            jerk = min(jerk, limits.jerk * ratio)
        return Limits(velocity, acceleration, jerk)

    def _check_linear_intent(self, held, prismatic_moves):
        moving = tuple(j.name for j in self.model.joints if j.prismatic and j.name not in held)
        if not isinstance(prismatic_moves, (tuple, list)) or moving != tuple(prismatic_moves):
            raise ConsoleError("target_changed", "升降目标与确认时不一致，请同步当前位置后重新预览")

    # ------------------------------------------------------------------ commands
    def preview(self, target: Mapping[str, float], gear_name: str) -> dict:
        with self._lock:
            gear, plan, held, review_id = self._plan_target(target, gear_name)
            start, goal = plan.origin, plan.target
            return {
                "target_review_id": review_id,
                "duration_s": plan.duration,
                "held_joints": held,
                "max_delta_deg": max(
                    [
                        math.degrees(abs(g - s))
                        for j, s, g in zip(self.model.joints, start, goal)
                        if not j.prismatic
                    ]
                    or [0.0]
                ),
                "max_delta_mm": max(
                    [
                        1000.0 * abs(g - s)
                        for j, s, g in zip(self.model.joints, start, goal)
                        if j.prismatic
                    ]
                    or [0.0]
                ),
                "gear": gear.name,
            }

    def execute(
        self,
        session: str,
        target: Mapping[str, float],
        gear_name: str,
        *,
        prismatic_moves=(),
        target_review_id=None,
    ) -> dict:
        if self.modes is not None:
            with self._lock:
                self._require_lease(session)
                if self._execution is not None or self._mode_busy:
                    raise ConsoleError("busy", "上一段运动或切换尚未结束")
                reason = self._motion_ready(allow_mode_switch=True)
                if reason:
                    raise ConsoleError("not_ready", reason)
                _, plan, held, _ = self._plan_target(target, gear_name, target_review_id)
                self._check_linear_intent(held, prismatic_moves)
                if plan.duration <= 0:
                    raise ConsoleError("no_motion", "目标与当前位置相同")
        with self._select_mode(session, "jtc"):
            with self._lock:
                self._require_lease(session)
                if self._execution is not None:
                    raise ConsoleError("busy", "上一段运动尚未结束")
                reason = self._motion_ready()
                if reason:
                    raise ConsoleError("not_ready", reason)
                gear, plan, held, _ = self._plan_target(target, gear_name, target_review_id)
                self._check_linear_intent(held, prismatic_moves)
                if plan.duration <= 0.0:
                    raise ConsoleError("no_motion", "目标与当前位置相同")
                points = plan.bounded_points(self.config.sample_period, 32)
                started = self._clock() + self.config.start_delay
                execution = _Execution("move", plan, gear, started)
                if CURRENT_OPERATION.get():
                    execution.operation = CURRENT_OPERATION.get().defer()
                self._reserve_motion(session)
                self._execution = execution
                self._last_result = ""
            # Preserve each cubic phase, without filling the startup lead with
            # thousands of redundant samples and ROS message conversions.
            self._send(execution, points)
            return {"duration_s": plan.duration}

    def stop(self) -> dict:
        """Smooth stop on the current line; any authenticated client may request it."""
        with self._lock:
            self._stop_authority()
            execution = self._execution
            if execution is None or execution.kind == "stop":
                return {"stopping": execution is not None}
            period = self.config.sample_period
            now = execution.plan_time(self._clock())
            try:
                stop, cut, points = stopping_points(
                    execution.plan,
                    now,
                    self.config.stop_lead,
                    period,
                    self._limits(execution.gear, execution.plan.origin, execution.plan.target),
                )
                stopping = _Execution("stop", stop, execution.gear, execution.started, cut)
                stopping.operation = CURRENT_OPERATION.get()
                if stopping.operation:
                    stopping.operation.defer()
                stopping.interrupted = (execution.operation,) if execution.operation else ()
                for op in stopping.interrupted:
                    op.event("cancel_requested", message="等待停止执行结果")
            except ValueError as error:
                self._execution = None
                self._authority_unknown = True
                self._authority_outcome_at = self._clock()
                self._last_result = "停止规划失败；取消/保持及受限停止未确认"
                if execution.operation:
                    execution.operation.finish("unknown", self._last_result)
                try:
                    self._driver.cancel()
                except Exception as cancel_error:
                    raise ConsoleError(
                        "stop_cancel_unconfirmed", self._last_result
                    ) from cancel_error
                raise ConsoleError("stop_unrepresentable", self._last_result) from error
            self._execution = stopping
        self._send(stopping, points)
        return {"stopping": True, "duration_s": stop.duration}

    def _send(self, execution: _Execution, points) -> None:
        def done(success: bool, message: str) -> None:
            with self._lock:
                if self._execution is not execution:
                    return  # superseded (e.g. by a stop)
                if execution.operation:
                    execution.operation.finish("succeeded" if success else "failed", message)
                for op in execution.interrupted:
                    op.finish(
                        "cancelled" if success else "unknown", "已停止" if success else message
                    )
                self._execution = None
                self._authority_outcome_at = self._clock()
                if execution.kind == "stop":
                    self._authority_unknown |= not success
                    self._last_result = "已停止" if success else f"停止失败：{message}"
                else:
                    self._last_result = "已到达" if success else f"运动未完成：{message}"
            if not success and execution.kind == "stop":
                self._driver.cancel()  # fall back to the controller's hold

        try:
            with self._lock:
                if self._execution is not execution:
                    return
                if execution.kind == "move":
                    self.authority.require(self._arm_permit)
                send_options = {}
                if execution.kind == "stop":
                    send_options["takeover_deadline"] = execution.started + execution.time_offset
                execution.started = self._driver.send(
                    self.joint_names,
                    points,
                    done,
                    execution.started,
                    start_delay=self.config.start_delay if execution.kind == "move" else 0.0,
                    **send_options,
                )
        except Exception as exc:  # noqa: BLE001 - report, never leave a phantom execution
            done(False, str(exc))
            raise ConsoleError("send_failed", f"轨迹发送失败：{exc}") from exc

    def begin_enable(self, session: str) -> None:
        with self._lock:
            self._require_lease(session)
            if self._mode_busy or self._execution is not None:
                raise ConsoleError("busy", "运动中不能切换使能")
            if self._enable_busy:
                raise ConsoleError("busy", "正在切换使能")
            self._reserve_motion(session)
            self._enable_busy = True

    def end_enable(self, *, confirmed=True) -> None:
        with self._lock:
            self._enable_busy = False
            self._authority_unknown |= not confirmed
            self._authority_outcome_at = self._clock()

    # ------------------------------------------------------------------ status
    def status(self, session: str) -> dict:
        with self._lock:
            self._expire_lease()
            robot, now = self.robot, self._clock()
            feedback_fresh = self._fresh(robot.feedback_at, self.config.max_feedback_age)
            execution = self._execution
            moving = None
            if execution is not None:
                elapsed = execution.plan_time(now)
                moving = {
                    "kind": execution.kind,
                    "elapsed_s": elapsed,
                    "duration_s": execution.plan.duration,
                    "target": dict(zip(self.joint_names, execution.plan.target)),
                    "commanded": dict(
                        zip(self.joint_names, execution.plan.state(elapsed).positions)
                    ),
                }
            ready = None if self.model is None else self._motion_ready(allow_mode_switch=True)
            return {
                "lease": self._lease_status(session),
                "scope": (robot.capability or {}).get("scope", ""),
                "control_authority": self.authority.poll(self._permit_for(session)),
                "control_mode": self.modes.status() if self.modes else None,
                "model_error": self.model_error,
                "feedback_fresh": feedback_fresh,
                "vacuum_pressure": self._vacuum_pressure_status(now),
                "positions": {n: robot.positions.get(n) for n in self.joint_names},
                "enable": {
                    "state": robot.enable_state
                    if self._fresh(robot.enable_at, STATE_STALE_S)
                    else "DISCONNECTED",
                    "stage": robot.enable_stage,
                    "busy": self._enable_busy,
                },
                "controller": {
                    "name": self.controller,
                    "active": robot.controller_active
                    and self._fresh(robot.controller_at, STATE_STALE_S),
                },
                "mock": robot.mock,
                "motion_ready": ready is None and feedback_fresh and not self._mode_busy,
                "not_ready_reason": ready or ("" if feedback_fresh else "关节反馈超时"),
                "moving": moving,
                "last_result": self._last_result,
            }

    def static_info(self) -> dict:
        with self._lock:
            return {
                "controller": self.controller,
                "prismatic_hold_m": PRISMATIC_HOLD_M,
                "joints": [
                    {
                        "name": j.name,
                        "lower": lo,
                        "upper": hi,
                        "model_velocity": j.velocity,
                        "kind": j.kind,
                    }
                    for j, (lo, hi) in zip(self.model.joints, self.bounds())
                ]
                if self.model
                else [],
                "gears": [
                    {
                        "name": g.name,
                        "label": g.label,
                        "velocity_deg_s": math.degrees(g.limits.velocity),
                        "acceleration_deg_s2": math.degrees(g.limits.acceleration),
                        "jerk_deg_s3": math.degrees(g.limits.jerk),
                        "prismatic_motion": g.prismatic_limits is not None,
                        "velocity_m_s": g.prismatic_limits.velocity if g.prismatic_limits else None,
                        "acceleration_m_s2": g.prismatic_limits.acceleration
                        if g.prismatic_limits
                        else None,
                        "jerk_m_s3": g.prismatic_limits.jerk if g.prismatic_limits else None,
                    }
                    for g in self.config.gears
                ],
                "arm_links": list(self.model.arm_links) if self.model else [],
            }


def _show(joint, value: float) -> str:
    """A joint value in the page unit: degrees, or millimetres for prismatic joints."""
    return f"{value * 1000.0:.0f} mm" if joint.prismatic else f"{math.degrees(value):.1f}°"
