"""Battery pack Key power-off guards of the real plc_io_modbus node (ELECTRI-270, no hardware)."""

import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

LEFT_KEY, RIGHT_KEY = 1, 2
PULSE_MS = 500


class FakeDio:
    """FC01 read coil / FC05 write coil with a write log: (monotonic time, address, on)."""

    def __init__(self, stuck_on=()):
        self.coils = {LEFT_KEY: False, RIGHT_KEY: False}
        for address in stuck_on:
            self.coils[address] = True
        self.writes = []
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(4)
        self.port = self.listener.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                connection, _ = self.listener.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(connection,), daemon=True).start()

    def _serve(self, connection):
        with connection:
            while True:
                header = connection.recv(7, socket.MSG_WAITALL)
                if len(header) < 7:
                    return
                tid, _, length, unit = struct.unpack(">HHHB", header)
                pdu = connection.recv(length - 1, socket.MSG_WAITALL)
                function, address, value = pdu[0], *struct.unpack(">HH", pdu[1:5])
                if function == 1:
                    body = bytes([1, 1, int(self.coils[address])])
                elif function == 5:
                    self.coils[address] = value == 0xFF00
                    self.writes.append((time.monotonic(), address, value == 0xFF00))
                    body = pdu[:5]
                else:
                    body = bytes([function | 0x80, 1])
                connection.sendall(struct.pack(">HHHB", tid, 0, len(body) + 1, unit) + body)

    def pulses(self, address):
        events = [(t, on) for t, a, on in self.writes if a == address]
        return [
            (events[i][0], events[i + 1][0])
            for i in range(len(events) - 1)
            if events[i][1] and not events[i + 1][1]
        ]


# One node per parameter set: a fresh start, a start with a persisted latch, and a stuck output.
@pytest.fixture(scope="module", params=["fresh", "persisted_left", "stuck_right"])
def keys(request, tmp_path_factory):
    latch = tmp_path_factory.mktemp(request.param) / "state" / "battery_key_latch.json"
    if request.param == "persisted_left":
        latch.parent.mkdir(parents=True)
        latch.write_text('{"left_powered_off": true, "right_powered_off": false}\n')
    fake = FakeDio(stuck_on=(RIGHT_KEY,) if request.param == "stuck_right" else ())
    parameters = {
        "digital.module.host": "127.0.0.1",
        "digital.module.port": fake.port,
        "analog.module.host": "127.0.0.1",
        "analog.module.port": fake.port,
        "battery_keys.enabled": True,
        "battery_keys.left.do_address": LEFT_KEY,
        "battery_keys.right.do_address": RIGHT_KEY,
        "battery_keys.pulse_ms": PULSE_MS,
        "battery_keys.latch_file": str(latch),
        "poll_period": 0.05,
    }
    arguments = [item for key, value in parameters.items() for item in ("-p", f"{key}:={value}")]
    executable = Path(get_package_prefix("periph_plc_io")) / "lib/periph_plc_io/plc_io_modbus"
    node = subprocess.Popen([str(executable), "--ros-args", *arguments], env=os.environ.copy())
    rclpy.init()
    try:
        peer = rclpy.create_node("battery_key_test_peer")
        states = []
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        peer.create_subscription(
            String,
            "/plc_io_modbus/battery/power_off_state",
            lambda m: states.append(json.loads(m.data)),
            qos,
        )
        clients = {
            (side, action): peer.create_client(Trigger, f"/plc_io_modbus/battery/{side}/{action}")
            for side in ("left", "right")
            for action in ("power_off", "replaced")
        }

        def call(side, action):
            future = clients[(side, action)].call_async(Trigger.Request())
            rclpy.spin_until_future_complete(peer, future, timeout_sec=10.0)
            return future.result()

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(peer, timeout_sec=0.02)

        for client in clients.values():
            assert client.wait_for_service(timeout_sec=10.0)
        spin(0.5)
        yield request.param, fake, call, spin, states, latch
    finally:
        rclpy.shutdown()
        node.terminate()
        node.wait(timeout=10)


def test_start_releases_a_stuck_key_and_publishes_the_persisted_latch(keys):
    case, fake, _, spin, states, _ = keys
    spin(0.3)
    assert not fake.coils[LEFT_KEY] and not fake.coils[RIGHT_KEY]
    if case == "stuck_right":
        assert [(a, on) for _, a, on in fake.writes] == [(RIGHT_KEY, False)]  # released, no press
    else:
        assert fake.writes == []
    expected_left = case == "persisted_left"
    assert states[-1] == {"left_powered_off": expected_left, "right_powered_off": False}


def test_power_off_pulses_once_then_latches_until_replaced(keys):
    case, fake, call, spin, states, latch = keys
    if case == "persisted_left":
        # A latch persisted by an earlier run blocks both packs until it is cleared.
        for side in ("left", "right"):
            refused = call(side, "power_off")
            assert not refused.success and "left battery" in refused.message
        assert fake.pulses(LEFT_KEY) == [] and fake.pulses(RIGHT_KEY) == []
        assert call("left", "replaced").success
    before = len(fake.writes)

    reply = call("left", "power_off")
    assert reply.success, reply.message
    pulses = fake.pulses(LEFT_KEY)
    assert len(pulses) == 1
    assert PULSE_MS / 1000 - 0.02 <= pulses[0][1] - pulses[0][0] <= PULSE_MS / 1000 + 0.3
    assert not fake.coils[LEFT_KEY]
    assert json.loads(latch.read_text()) == {"left_powered_off": True, "right_powered_off": False}
    spin(0.2)
    assert states[-1]["left_powered_off"] is True

    writes = len(fake.writes)
    again = call("left", "power_off")  # a second pulse would switch the pack back on
    assert not again.success and "already powered off" in again.message
    other = call("right", "power_off")  # never both packs
    assert not other.success and "left battery is powered off" in other.message
    assert len(fake.writes) == writes

    assert call("left", "replaced").success
    assert json.loads(latch.read_text())["left_powered_off"] is False
    right = call("right", "power_off")
    assert right.success, right.message
    assert len(fake.pulses(RIGHT_KEY)) == 1 and not fake.coils[RIGHT_KEY]
    assert call("right", "replaced").success
    spin(0.2)
    assert states[-1] == {"left_powered_off": False, "right_powered_off": False}
    assert len(fake.writes) - before == 4  # exactly two ON/OFF pulses
