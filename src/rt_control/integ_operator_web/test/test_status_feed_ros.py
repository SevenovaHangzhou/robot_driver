"""Status feed subscriptions and conversion of ROS sensor messages."""

import json
import math
from pathlib import Path
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
import robot_interfaces_qos
from sensor_msgs.msg import BatteryState, JointState, Range

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integ_operator_web.status.feed import STALE_S, Feed, FeedNode, document  # noqa: E402

# Published by ctrl_swerve (R-OUT-02 in robot_interfaces contract/endpoints.yaml).
SWERVE_ODOMETRY = "/rt/base/odom"


def test_chassis_speed_comes_from_the_swerve_odometry():
    rclpy.init()
    try:
        feed = Feed()
        node = FeedNode(feed)
        source = rclpy.create_node("swerve_odometry_source")
        publisher = source.create_publisher(
            Odometry, SWERVE_ODOMETRY, robot_interfaces_qos.fast_state()
        )
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(source)
        message = Odometry()
        message.twist.twist.linear.x = 0.3
        message.twist.twist.angular.z = -0.2
        deadline = time.monotonic() + 5.0
        while feed.odometry is None and time.monotonic() < deadline:
            publisher.publish(message)
            executor.spin_once(timeout_sec=0.05)
        assert feed.odometry is not None
        assert feed.odometry.value == {"vx": 0.3, "vy": 0.0, "wz": -0.2}
    finally:
        rclpy.shutdown()


def test_nonfinite_measurements_preserve_channel_quality_and_other_readings():
    rclpy.init()
    try:
        feed = Feed(clock=lambda: 10.0)
        node = FeedNode(feed)
        for index, distance in enumerate((math.inf, math.nan, -math.inf, 1.7554)):
            node._sonar(index, Range(range=distance))
        node._battery(
            0,
            BatteryState(
                present=True,
                percentage=math.nan,
                current=-math.inf,
                voltage=51.2341,
                temperature=math.inf,
            ),
        )
        node._joints(JointState(name=["a", "b"], position=[math.inf, 0.2]))
        odom = Odometry()
        odom.twist.twist.linear.x = -math.inf
        odom.twist.twist.linear.y = 0.12345
        node._odometry(odom)

        data = document(feed, state_period_s=1, roles={"lift": "a"}, now=10.0)
        json.dumps(data, allow_nan=False)
        assert data["chassis"]["sonar"] == [None, None, None, 1.755, None, None, None, None]
        sources = data["data_quality"]["sources"]
        assert [sources[f"sonar{i}"]["state"] for i in range(1, 6)] == [
            "no_target",
            "invalid",
            "invalid",
            "valid",
            "missing",
        ]
        assert data["joints"] == {"b": 0.2}
        assert data["pose"]["lift_m"] is None
        assert data["data_quality"]["roles"]["lift"]["state"] == "invalid"
        assert data["chassis"]["vx"] is None and data["chassis"]["vy"] == 0.12345
        battery = data["batteries"][0]
        assert battery["soc_pct"] is battery["current_a"] is battery["temperature_c"] is None
        assert battery["voltage_v"] == 51.234

        expired = document(feed, state_period_s=1, now=10.0 + STALE_S + 1)
        assert expired["chassis"]["sonar"] == [None] * 8
        assert expired["data_quality"]["sources"]["sonar1"]["state"] == "stale"
        assert expired["data_quality"]["sources"]["sonar2"]["state"] == "stale"
    finally:
        rclpy.shutdown()
