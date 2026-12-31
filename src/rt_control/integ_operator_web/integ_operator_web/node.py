"""ROS connection of the chassis operator console.

Public interfaces only: the scope runtime's ``/rt/capabilities`` declaration,
``/rt/enable``, ``/rt/disable``, ``/rt/reset_fault`` (FAILED only), controller-manager and
controller parameter services, ``/diagnostics`` and the declared chassis command interface
(velocity, or trajectory command with its state and configuration). The console
never starts hardware, writes drive words or enables on its own.
"""

from __future__ import annotations

from pathlib import Path
import signal
import threading
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import robot_interfaces_qos

from .chassis_connection import TRAJECTORY_STATE, ChassisConnection
from .chassis_teleop import Stop, TrajectoryTeleop
from .config import build_config, load_token
from .soft_stop import SoftStop
from .teleop import PUBLISH_RATE_HZ, DriveArbiter


class OperatorWebNode(Node):
    def __init__(self, *, software_test_only=False):
        super().__init__("integ_operator_web")
        defaults = {
            "bind_host": "127.0.0.1",
            "port": 18120,
            "command_topic": "/rt/base/cmd_vel",
            "controller_node": "/swerve_controller",
            "gear_names": ["leisure", "sport"],
            "gear_linear_speeds": [0.05, 0.15],
            "gear_angular_speeds": [0.1, 0.3],
            "linear_limits": [0.3, 0.5, 1.0, 2.0],
            "angular_limits": [0.6, 1.0, 2.0, 4.0],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter("static_dir", "")
        # Status page: read-only MJPEG preview base URL of the NX camera service ("" hides cameras).
        self.declare_parameter("status_camera_base", "")
        # Status page: label shown next to "机器人状态"; the machine configuration supplies it.
        self.declare_parameter("status_robot_label", "")
        # Status page: log-station base URL for cycle statistics and waveform links ("" disables).
        self.declare_parameter("status_log_url", "")
        # Browser-facing base of the same station; ":PORT" means the host the page was opened on.
        # Empty: the links use status_log_url.
        self.declare_parameter("status_log_public_url", "")
        # Status page: joint names for the pose readouts, as deployed (empty means not shown).
        for role in (
            "status_joint_lift",
            "status_joint_head_yaw",
            "status_joint_head_pitch",
            "status_joint_steer1",
            "status_joint_steer2",
            "status_joint_steer3",
            "status_joint_steer4",
        ):
            self.declare_parameter(role, "")
        self.config = build_config(**{k: self.get_parameter(k).value for k in defaults})
        self.arbiter = DriveArbiter(self.config.gears, self.config.limits, time.monotonic)
        # The velocity publisher exists only while this web is commanding the chassis: navigation
        # allows no other publisher on that topic while the web is not in control (N-04).
        self.publisher = None
        self._publisher_lock = threading.Lock()
        self.teleop = TrajectoryTeleop(self._send_trajectory)
        self._trajectory_inputs = []
        self.backend = ChassisConnection(self, software_test_only)
        # A held stick must not drive on after the release: a soft stop ends the web's lease.
        self.soft_stop = SoftStop(self, on_latched=self.arbiter.soft_stop)
        self.create_timer(1 / PUBLISH_RATE_HZ, self.publish_command)

    def command_subscribers(self):
        return self.count_subscribers(self.backend.command_topic())

    def publish_zero(self):
        # Only a web that is commanding has a publisher, and only then is there motion to stop.
        if self.backend.trajectory_mode():
            if self._publisher_exists():
                self.teleop.request_stop()
            return
        with self._publisher_lock:
            if self.publisher is not None:
                self.publisher.publish(Twist())

    def _follow_mode(self):
        """Match publisher and subscriptions to the command interface the chassis declares."""
        trajectory = self.backend.trajectory_mode()
        if trajectory == bool(self._trajectory_inputs):
            return trajectory
        self._drop_publisher()
        for subscription in self._trajectory_inputs:
            self.destroy_subscription(subscription)
        self._trajectory_inputs = []
        if trajectory:
            from robot_rt_control_interfaces.msg import (
                SwerveTrajectoryConfigurationSnapshot,
                SwerveTrajectoryStateV2,
            )

            topic = self.backend.capability[1][TRAJECTORY_STATE]["topic"]
            self._trajectory_inputs = [
                self.create_subscription(
                    SwerveTrajectoryStateV2,
                    topic,
                    lambda message: self.teleop.on_state(message, time.monotonic()),
                    robot_interfaces_qos.rolling_state(),
                ),
                self.create_subscription(
                    SwerveTrajectoryConfigurationSnapshot,
                    topic.rsplit("/", 1)[0] + "/configuration",
                    self.teleop.on_configuration,
                    robot_interfaces_qos.latched(),
                ),
            ]
        return trajectory

    def _drive_trajectory(self):
        allowed = self.backend.allowed()
        if not allowed:
            self.arbiter.reset_motion("chassis_not_enabled")
        # The arbiter still owns the lease, input shaping and the 200 ms input watchdog.
        active = allowed and self.arbiter.tick() is not None
        if not active and not self.teleop.stopping:
            if self._publisher_exists():
                # Control ended: stop what this web started before leaving the topic.
                if self.teleop.moving():
                    self.teleop.request_stop()
                else:
                    self._drop_publisher()
                    return
            else:
                return
        snapshot = self.arbiter.snapshot()
        leaving = snapshot.last_stop_reason in ("server_shutdown", "process_shutdown")
        if leaving and not self._publisher_exists():
            return  # leaving must not end a trajectory that another sender is running
        self._ensure_trajectory_publisher()
        target = snapshot.target if active else (0.0, 0.0, 0.0)
        self.teleop.tick(target, time.monotonic(), self.get_clock().now().nanoseconds)

    def _publisher_exists(self):
        with self._publisher_lock:
            return self.publisher is not None

    def _ensure_trajectory_publisher(self):
        from robot_navigation_interfaces.msg import SwerveTrajectoryCommand

        with self._publisher_lock:
            if self.publisher is None:
                self.publisher = self.create_publisher(
                    SwerveTrajectoryCommand,
                    self.backend.command_topic(),
                    robot_interfaces_qos.control(),
                )

    def _send_trajectory(self, command):
        """Publish one command; False when nobody receives it.

        Navigation keeps its publisher and yields while this one exists (user 2026-12-29); motion
        it had installed is stopped by the teleop before the first command.
        """
        from robot_navigation_interfaces.msg import SwerveTrajectoryCommand
        from robot_system_interfaces.msg import SwerveTrajectorySegment

        with self._publisher_lock:
            if self.publisher is None or self.publisher.get_subscription_count() == 0:
                return False
            message = SwerveTrajectoryCommand()
            message.activation_session.uuid = list(command.session)
            message.epoch, message.sequence = command.epoch, command.sequence
            if isinstance(command, Stop):
                message.operation = SwerveTrajectoryCommand.STOP
                self.publisher.publish(message)
                return True
            message.operation = SwerveTrajectoryCommand.REPLACE
            message.base_revision = command.base_revision
            message.limits_version = command.limits_version
            message.replace_from.sec, message.replace_from.nanosec = divmod(
                command.replace_from_ns, 1_000_000_000
            )
            message.track_end_s = command.request.track_end_s
            for source in command.request.segments[: command.request.count]:
                segment = SwerveTrajectorySegment(kind=source.kind, duration_s=source.duration_s)
                for name in (
                    "vx",
                    "vy",
                    "omega",
                    "steering_angle",
                    "steering_rate",
                    "steering_acceleration",
                    "steering_coefficients",
                ):
                    setattr(segment, name, list(getattr(source, name)))
                for name in (
                    "steering_min_angle",
                    "steering_max_angle",
                    "steering_derivative_bounds",
                    "wheel_derivative_bounds",
                    "planar",
                    "angular",
                    "equivalent",
                ):
                    setattr(segment.bounds, name, list(getattr(source, name)))
                segment.bounds.centripetal = source.centripetal
                message.segments.append(segment)
            self.publisher.publish(message)
            return True

    def publish_command(self):
        if self._follow_mode():
            self._drive_trajectory()
            return
        if not self.backend.allowed():
            self.arbiter.reset_motion("chassis_not_enabled")
            self._drop_publisher()
            return
        command = self.arbiter.tick()
        if command is None:
            # No lease and the trailing zeros are out: stop being a publisher.
            self._drop_publisher()
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = command
        with self._publisher_lock:
            if self.publisher is None:
                self.publisher = self.create_publisher(
                    Twist, self.config.command_topic, robot_interfaces_qos.control()
                )
            self.publisher.publish(msg)

    def _drop_publisher(self):
        with self._publisher_lock:
            if self.publisher is not None:
                self.destroy_publisher(self.publisher)
                self.publisher = None

    def robot_status(self):
        trajectory = self.backend.trajectory_mode()
        return {
            "drive_note": self.teleop.note if trajectory else "",
            "reference_twist": self.teleop.reference_twist(time.monotonic()) if trajectory else None,
            "chassis": self.backend.status(),
            "drive_available": self.backend.allowed(),
            "command_subscribers": self.command_subscribers(),
        }


def arm_page(arm, sessions, operators, audit, static_dir):
    """The arm page and its ROS bridge (own executor thread), sharing login, lease rule and audit."""
    from ament_index_python.packages import get_package_share_directory
    import yaml

    from .arm.console import ArmConsole
    from .arm.console_types import config_from_mapping
    from .arm.page import ArmPage
    from .arm.ros_bridge import RosBridge, spin_in_background

    config = config_from_mapping(yaml.safe_load(arm["config"].read_text(encoding="utf-8")))
    bridge = RosBridge(arm["joint_state_topic"], vacuum_ros=arm.get("vacuum_ros", False))
    console = ArmConsole(config, "", bridge, robot_id=arm.get("robot_id", ""))
    bridge.attach_console(console)
    spin_in_background(bridge)
    vacuum = None
    if bridge.pumps is not None:
        from .arm.ros_vacuum import RosVacuum

        vacuum = RosVacuum(pumps=bridge.pumps)
    page = ArmPage(
        console,
        sessions,
        operators,
        static_dir / "arm",
        get_package_share_directory,
        bridge.set_enabled,
        bridge.reset_fault,
        audit,
        view_model_share=arm["view_model_share"],
        view_model_file=arm["view_model_file"],
        view_meshes=arm.get("prepared_meshes"),
        vacuum=vacuum,
        battery_keys=bridge.battery_keys,
    )
    return page, bridge


def head_page(head, sessions, operators, audit, static_dir, arm_control=None):
    """The head page and its ROS bridge (own executor thread)."""
    import yaml

    from .arm.ros_bridge import spin_in_background
    from .head.console import HeadConsole
    from .head.page import HeadPage
    from .head.ros_bridge import HeadBridge

    bridge = HeadBridge(head["joint_state_topic"])
    console = HeadConsole(
        yaml.safe_load(head["config"].read_text(encoding="utf-8")), bridge.publish
    )
    bridge.console = console
    spin_in_background(bridge)
    page = HeadPage(
        console,
        sessions,
        operators,
        static_dir / "head",
        bridge.set_enabled,
        bridge.reset_fault,
        audit,
        arm_control=arm_control,
    )
    return page, bridge


def status_page(
    node,
    sessions,
    static_dir,
    *,
    camera_base="",
    robot_label="",
    roles=None,
    log_url="",
    log_public_url="",
    model_file=None,
    mesh_lookup=None,
    view_meshes=None,
):
    """The read-only status page and its own subscription thread."""
    from .status.feed import Feed, FeedNode
    from .status.logstation import LogStation
    from .status.page import StatusPage

    feed = Feed()
    feed_node = FeedNode(feed)
    executor = SingleThreadedExecutor()
    executor.add_node(feed_node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    threading.Thread(target=spin, name="operator-status", daemon=True).start()
    page = StatusPage(
        feed,
        sessions,
        static_dir / "status",
        camera_base=camera_base,
        robot_label=robot_label,
        roles=roles,
        log_station=LogStation(log_url, public_base=log_public_url),
        model_file=model_file,
        mesh_lookup=mesh_lookup,
        view_meshes=view_meshes,
    )
    # Polling starts in app start-up: at node start-up there is no running event loop yet.
    return page, feed_node


def main(argv=None, *, software_test_only=False, audit_path=None, arm=None, head=None):
    from aiohttp import web

    from .audit import AuditLog
    from .operators import Operators
    from .server import OperatorServer
    from .session import Sessions
    from .soft_stop import SoftStopRoutes

    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = OperatorWebNode(software_test_only=software_test_only)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    sessions, operators, audit = Sessions(load_token()), Operators(), AuditLog(audit_path)
    static_dir = Path(node.get_parameter("static_dir").value)
    # The status page reuses the arm page's installed model share for the whole-vehicle view.
    model_file = mesh_lookup = None
    if arm is not None:
        from .arm.model import resolve_mesh
        from ament_index_python.packages import get_package_share_directory

        model_file = arm.get("view_model_file")
        view_share = arm["view_model_share"]
        view_share = view_share.resolve() if view_share is not None else None

        def mesh_lookup(path, share=view_share):
            # The browser URL omits "package://", so the resolver needs the package name only.
            relative = path.lstrip("/")
            found = resolve_mesh(
                relative,
                lambda package: str(share) if share else get_package_share_directory(package),
            )
            if found is None and share is not None:
                candidate = Path(share) / relative
                found = str(candidate) if candidate.is_file() else None
            return found

    view_meshes = arm.get("prepared_meshes") if arm else None
    status, status_node = status_page(
        node,
        sessions,
        static_dir,
        camera_base=node.get_parameter("status_camera_base").value,
        robot_label=node.get_parameter("status_robot_label").value,
        log_url=node.get_parameter("status_log_url").value,
        log_public_url=node.get_parameter("status_log_public_url").value,
        roles={
            key: node.get_parameter(f"status_joint_{key}").value
            for key in ("lift", "head_yaw", "head_pitch", "steer1", "steer2", "steer3", "steer4")
        },
        model_file=model_file,
        mesh_lookup=mesh_lookup,
        view_meshes=view_meshes,
    )
    pages, bridge = (status,), None
    arm_control = None
    if arm is not None:
        page, bridge = arm_page(arm, sessions, operators, audit, static_dir)
        arm_control = page.console
        pages = (status, page)
    head_bridge = None
    if head is not None:
        page, head_bridge = head_page(head, sessions, operators, audit, static_dir, arm_control)
        pages = (*pages, page)
    pages = (*pages, SoftStopRoutes(node.soft_stop, sessions, audit))
    # The status page pulls the read-only camera preview straight from the NX.
    camera_origin = (node.get_parameter("status_camera_base").value or "").rstrip("/")
    server = OperatorServer(
        node.arbiter,
        sessions,
        node.robot_status,
        static_dir,
        module_operation=node.backend.operate,
        drive_allowed=node.backend.allowed,
        audit=audit,
        operators=operators,
        pages=pages,
        arm_control=arm_control,
        sensor_sources=(camera_origin,),
    )

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, name="operator-ros", daemon=True)
    thread.start()
    try:
        web.run_app(
            server.build_app(),
            host=node.config.bind_host,
            port=node.config.port,
            access_log=None,
            print=None,
        )
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.arbiter.reset_motion("process_shutdown")
        for _ in range(3):
            node.publish_zero()
        # In trajectory mode the running timer sends STOP; the authorized window ends the motion
        # in any case.
        deadline = time.monotonic() + 0.5
        while node.teleop.stopping and time.monotonic() < deadline:
            time.sleep(0.02)
        executor.shutdown()
        thread.join(timeout=2)
        node.destroy_node()
        if bridge is not None:
            bridge.destroy_node()
        status_node.destroy_node()
        if head_bridge is not None:
            head_bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
