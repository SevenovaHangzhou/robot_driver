"""Chassis status as the console sees a ready, idle scope runtime."""

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from integ_operator_web.chassis_connection import ChassisConnection  # noqa: E402
from integ_operator_web.enable_services import EnableServices  # noqa: E402
from rt_control_interfaces.srv import RtEnable  # noqa: E402
from std_msgs.msg import String  # noqa: E402

STEERING = [f"steer{i}" for i in range(1, 5)]
DRIVE = [f"wheel{i}" for i in range(1, 5)]
TOPIC = "/rt/base/cmd_vel"


class ReadyClient:
    def service_is_ready(self):
        return True


class FakeNode:
    def __init__(self):
        self.config = SimpleNamespace(controller_node="/swerve_controller", command_topic=TOPIC)
        self.clients = {}

    def create_subscription(self, *args, **kwargs):
        return None

    def create_client(self, service_type, name, **kwargs):
        self.clients[name] = service_type
        return ReadyClient()

    def destroy_client(self, client):
        return None

    def create_timer(self, *args, **kwargs):
        return None


def ready_connection():
    connection = ChassisConnection(FakeNode(), software_test_only=False)
    connection.capabilities(
        String(
            data=json.dumps(
                {
                    "schema_version": 1,
                    "capabilities": [
                        {"name": "enable"},
                        {"name": "chassis_velocity", "topic": TOPIC},
                    ],
                }
            )
        )
    )
    now = time.monotonic()
    connection.hardware, connection.hardware_at = True, now
    connection.steering, connection.drive, connection.topic = STEERING, DRIVE, TOPIC
    connection.parameters_at = now
    connection.managed = STEERING + DRIVE
    connection.state, connection.diag_at = "IDLE", now
    return connection


def test_chassis_and_arm_head_bind_the_same_internal_operator_services():
    chassis, arm_head = FakeNode(), FakeNode()
    ChassisConnection(chassis, software_test_only=False)
    EnableServices(arm_head, callback_group=None, error=RuntimeError)
    for node in (chassis, arm_head):
        for name in ("/rt/enable", "/rt/disable", "/rt/reset_fault"):
            assert node.clients[name] is RtEnable


def test_ready_idle_chassis_is_connected_and_can_enable():
    status = ready_connection().status()

    assert status["connected"] is True
    assert status["can_enable"] is True
    assert status["message"] == "未使能"


def test_whole_machine_manager_with_more_joints_is_connected():
    connection = ready_connection()
    connection.managed = STEERING + DRIVE + ["updown", "left_joint1", "right_joint1"]

    assert connection.status()["connected"] is True


def test_manager_missing_a_chassis_axis_is_not_connected():
    connection = ready_connection()
    connection.managed = STEERING + DRIVE[:3] + ["updown"]

    status = connection.status()
    assert status["connected"] is False
    assert status["message"] == "正在连接底盘接口"


def test_trajectory_chassis_uses_the_declared_controller_and_topic():
    node = FakeNode()
    connection = ChassisConnection(node, software_test_only=False)
    capabilities = [
        {"name": "enable"},
        {
            "name": "chassis_trajectory_command",
            "topic": "/rt/base/trajectory/command",
            "controller": "swerve_trajectory_controller",
        },
        {"name": "chassis_trajectory_state", "topic": "/rt/base/trajectory/state"},
    ]
    connection.capabilities(
        String(data=json.dumps({"schema_version": 1, "capabilities": capabilities}))
    )
    assert connection.trajectory_mode() is True
    assert connection.command_topic() == "/rt/base/trajectory/command"
    assert "/swerve_trajectory_controller/get_parameters" in node.clients

    capabilities[1:] = [{"name": "chassis_velocity", "topic": TOPIC}]
    connection.capabilities(
        String(data=json.dumps({"schema_version": 1, "capabilities": capabilities}))
    )
    assert connection.trajectory_mode() is False
    assert connection.command_topic() == TOPIC
    assert connection.controller == "/swerve_controller"
