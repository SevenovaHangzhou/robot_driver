"""The web is a publisher on the chassis velocity topic only while it holds chassis control.

Navigation does not allow a second publisher on that topic (N-04), so an idle web must not have one.
"""

import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integ_operator_web.node import OperatorWebNode  # noqa: E402


def wait_until(executor, condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    return condition()


def test_publisher_exists_only_while_the_web_holds_control():
    rclpy.init()
    try:
        web = OperatorWebNode()
        web.backend.allowed = lambda: True  # an enabled chassis with a velocity subscriber
        observer = rclpy.create_node("navigation_observer")
        topic = web.config.command_topic
        executor = SingleThreadedExecutor()
        executor.add_node(web)
        executor.add_node(observer)

        def publishers():
            return observer.count_publishers(topic)

        executor.spin_once(timeout_sec=0.2)
        assert publishers() == 0

        web.arbiter.acquire("operator")
        assert wait_until(executor, lambda: publishers() == 1)

        web.arbiter.release("operator")
        assert wait_until(executor, lambda: publishers() == 0)
    finally:
        rclpy.shutdown()


def test_no_publisher_while_the_chassis_does_not_accept_commands():
    rclpy.init()
    try:
        web = OperatorWebNode()
        web.backend.allowed = lambda: False  # e.g. chassis disabled
        observer = rclpy.create_node("navigation_observer")
        executor = SingleThreadedExecutor()
        executor.add_node(web)
        executor.add_node(observer)

        web.arbiter.acquire("operator")
        assert not wait_until(
            executor, lambda: observer.count_publishers(web.config.command_topic) > 0, timeout=1.0
        )
    finally:
        rclpy.shutdown()


COMMAND = "/rt/base/trajectory/command"


def trajectory_web():
    """Return a web on a trajectory chassis that is executing somebody else's trajectory."""
    from integ_operator_web.chassis_teleop import TRACK

    web = OperatorWebNode()
    web.backend.allowed = lambda: True
    capabilities = [
        {"name": "enable"},
        {
            "name": "chassis_trajectory_command",
            "topic": COMMAND,
            "controller": "swerve_trajectory_controller",
        },
        {"name": "chassis_trajectory_state", "topic": "/rt/base/trajectory/state"},
    ]
    web.backend.capabilities(
        String(data=json.dumps({"schema_version": 1, "capabilities": capabilities}))
    )
    state = SimpleNamespace(
        activation_session=SimpleNamespace(uuid=bytes(range(16))),
        epoch=3,
        phase=TRACK,
        timeline_revision=41,
        last_consumed_sequence=41,
        reference_valid=True,
        body_twist=[0.1, 0.0, 0.0],
    )
    web.create_timer(0.02, lambda: web.teleop.on_state(state, time.monotonic()))
    return web


def run_trajectory_web(action):
    """Return the commands received within a second of ``action``."""
    from robot_interfaces_qos import control
    from robot_navigation_interfaces.msg import SwerveTrajectoryCommand

    rclpy.init()
    try:
        web, chassis, received = trajectory_web(), rclpy.create_node("chassis"), []
        chassis.create_subscription(SwerveTrajectoryCommand, COMMAND, received.append, control())
        executor = SingleThreadedExecutor()
        executor.add_node(web)
        executor.add_node(chassis)
        wait_until(executor, lambda: False, timeout=0.5)
        assert chassis.count_publishers(COMMAND) == 0
        action(web)
        wait_until(executor, lambda: False, timeout=1.0)
        return received
    finally:
        rclpy.shutdown()


def test_leaving_web_does_not_end_the_trajectory_of_another_sender():
    def leave(web):
        web.arbiter.soft_stop("server_shutdown")
        web.arbiter.reset_motion("process_shutdown")
        web.publish_zero()

    assert run_trajectory_web(leave) == []


def test_soft_stop_button_ends_the_trajectory_of_another_sender():
    received = run_trajectory_web(lambda web: web.arbiter.soft_stop())
    assert received and all(m.operation == m.STOP and m.epoch == 3 for m in received)
    assert received[0].sequence > 41
