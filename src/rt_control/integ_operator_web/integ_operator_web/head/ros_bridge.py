"""ROS 2 side of the head page: public capability, joint states, diagnostics, enable services."""

from __future__ import annotations

import json
import threading
import time
from typing import Optional

from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_rt_control_interfaces.action import MoveHead
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from ..arm.model import load_arm_model
from ..enable_services import EnableServices
from .console import HeadConsole, HeadError

CAPABILITY = "head_move"
ENABLE_DIAGNOSTIC = "/robot/rt_control/enable_manager"
# The head action answers a goal or cancel within a control period; this only bounds a lost server.
ACTION_REPLY_S = 2.0
# A lost joint name or robot model reply is dropped after this time and the request repeated.
MODEL_REPLY_S = 3.0


class HeadBridge(Node):
    """Feeds ``HeadConsole`` and sends its targets as /rt/head/move goals (R-IN-16)."""

    def __init__(self, joint_state_topic: str) -> None:
        super().__init__("integ_operator_web_head")
        self.console: Optional[HeadConsole] = None
        self._group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._client = None
        self._action = ""
        self._goal = None
        self._controller_parameters = None
        self._joint_names: tuple[str, ...] = ()
        self._model_request = None  # (future, sent at, client): the one query in flight
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String, "/rt/capabilities", self._capabilities, latched, callback_group=self._group
        )
        self.create_subscription(
            JointState, joint_state_topic, self._joint_states, 10, callback_group=self._group
        )
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self._diagnostics, 10, callback_group=self._group
        )
        self._manager_parameters = self.create_client(
            GetParameters, "/controller_manager/get_parameters", callback_group=self._group
        )
        services = EnableServices(self, self._group, HeadError)
        self.set_enabled = services.set_enabled
        self.reset_fault = services.reset_fault
        self.create_timer(0.5, self._refresh, callback_group=self._group)

    def _wait(self, future, late: str):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(ACTION_REPLY_S):
            raise HeadError("head_action_timeout", late)
        return future.result()

    def publish(self, positions: list[float]):
        """A busy head rejects new goals, so the running goal is cancelled (and held) first."""
        with self._lock:
            client, previous = self._client, self._goal
        if client is None:
            raise HeadError("capability_missing", "运行栈未声明头部运动能力")
        if previous is not None:
            self._wait(previous.cancel_goal_async(), "头部运动取消无响应")
            self._wait(previous.get_result_async(), "头部运动未结束")
        goal = MoveHead.Goal(
            head_joint_position_rad=positions[0], head_pitch_joint_position_rad=positions[1]
        )
        handle = self._wait(client.send_goal_async(goal), "头部运动服务无响应")
        if not handle.accepted:
            raise HeadError("head_busy", "头部运动被拒绝")
        with self._lock:
            self._goal = handle
        from concurrent.futures import Future

        completion = Future()

        def finished(response):
            try:
                wrapped = response.result()
                error = wrapped.result.error
                state = (
                    "succeeded"
                    if wrapped.status == 4 and error.code == 0
                    else ("cancelled" if wrapped.status == 5 else "failed")
                )
                completion.set_result(
                    {
                        "state": state,
                        "message": error.message
                        or {
                            "succeeded": "头部执行完成",
                            "cancelled": "头部执行已取消",
                            "failed": "头部执行失败",
                        }[state],
                    }
                )
            except Exception as exc:
                completion.set_exception(exc)

        handle.get_result_async().add_done_callback(finished)
        return completion

    def _capabilities(self, message: String) -> None:
        try:
            document = json.loads(message.data)
            item = {entry["name"]: entry for entry in document["capabilities"]}[CAPABILITY]
            capability = {
                "topic": item["topic"],
                "controller": item["controller"],
                "mock": bool(document["use_mock_hardware"]),
                "scope": document.get("control_scope", ""),
            }
        except (ValueError, KeyError, TypeError):
            capability = None
        with self._lock:
            if capability is not None and self._client is None:
                self._client = ActionClient(
                    self, MoveHead, capability["topic"], callback_group=self._group
                )
                self._action = capability["topic"]
                self._controller_parameters = self.create_client(
                    GetParameters,
                    f"/{capability['controller']}/get_parameters",
                    callback_group=self._group,
                )
            elif capability is not None and capability["topic"] != self._action:
                self.get_logger().error("head capability changed; restart the operator web")
                return
        if self.console is not None:
            self.console.update(capability=capability)

    def _refresh(self) -> None:
        """Query what is still missing: the controller's joint names, then the robot model."""
        console = self.console
        if console is None or console.joints or self._controller_parameters is None:
            return
        if self._model_request is not None:
            future, sent_at, client = self._model_request
            if time.monotonic() - sent_at < MODEL_REPLY_S:
                return
            client.remove_pending_request(future)
            self._model_request = None
            console.update(model_error="读取头部关节或机器人模型超时，正在重试")
        client, name = (
            (self._manager_parameters, "robot_description")
            if self._joint_names
            else (self._controller_parameters, "joints")
        )
        if not client.service_is_ready():
            return
        future = client.call_async(GetParameters.Request(names=[name]))
        self._model_request = (future, time.monotonic(), client)
        future.add_done_callback(self._received_model)

    def _received_model(self, future) -> None:
        request = self._model_request
        if request is None or request[0] is not future:
            return  # late reply of a request that was given up
        try:
            [value] = future.result().values
            if not self._joint_names:
                self._joint_names = tuple(value.string_array_value)
            else:
                model = load_arm_model(value.string_value, self._joint_names)
                limits = {joint.name: (joint.lower, joint.upper) for joint in model.joints}
                self.console.set_model(self._joint_names, limits)
        except Exception as exc:  # noqa: BLE001 - shown to the operator; the next refresh retries
            self.console.update(model_error=f"头部模型加载失败：{exc}")
        self._model_request = None

    def _joint_states(self, message: JointState) -> None:
        if self.console is None or len(message.name) != len(message.position):
            return
        positions = {**self.console.positions, **dict(zip(message.name, message.position))}
        self.console.update(positions=positions, feedback_at=time.monotonic())

    def _diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name != ENABLE_DIAGNOSTIC or self.console is None:
                continue
            values = {item.key: item.value for item in status.values}
            allowed = [v for k, v in values.items() if k.endswith(".motion_allowed")]
            faults = [v for k, v in values.items() if k.endswith(".fault_latched")]
            self.console.update(
                enable_state=values.get("state", "UNKNOWN"),
                motion_allowed=bool(allowed) and all(v == "true" for v in allowed),
                device_fault=any(v == "true" for v in faults),
                enable_at=time.monotonic(),
            )
