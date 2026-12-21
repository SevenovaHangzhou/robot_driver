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


def test_start_synchronizes_levels_to_persisted_latch(keys):
    case, fake, _, spin, states, _ = keys
    spin(0.3)
    expected_left = case == "persisted_left"
    assert fake.coils[LEFT_KEY] is expected_left
    assert fake.coils[RIGHT_KEY] is False
    if case == "persisted_left":
        assert [(a, on) for _, a, on in fake.writes] == [(LEFT_KEY, True)]
    elif case == "stuck_right":
        assert [(a, on) for _, a, on in fake.writes] == [(RIGHT_KEY, False)]
    else:
        assert fake.writes == []
    assert states[-1] == {"left_powered_off": expected_left, "right_powered_off": False}


def test_power_off_holds_level_then_latches_until_replaced(keys):
    case, fake, call, spin, states, latch = keys
    if case == "persisted_left":
        # A latch persisted by an earlier run blocks both packs until it is cleared.
        for side in ("left", "right"):
            refused = call(side, "power_off")
            assert not refused.success and "left battery" in refused.message
        assert call("left", "replaced").success
    before = len(fake.writes)

    reply = call("left", "power_off")
    assert reply.success, reply.message
    assert fake.coils[LEFT_KEY]
    assert json.loads(latch.read_text()) == {"left_powered_off": True, "right_powered_off": False}
    spin(0.2)
    assert states[-1]["left_powered_off"] is True

    writes = len(fake.writes)
    again = call("left", "power_off")  # a second level request must not change the state
    assert not again.success and "already powered off" in again.message
    right = call("right", "power_off")
    assert not right.success and "left battery is powered off" in right.message
    assert len(fake.writes) == writes

    assert call("left", "replaced").success
    assert not fake.coils[LEFT_KEY]
    assert json.loads(latch.read_text())["left_powered_off"] is False
    right = call("right", "power_off")
    assert right.success, right.message
    assert fake.coils[RIGHT_KEY]
    assert call("right", "replaced").success
    spin(0.2)
    assert states[-1] == {"left_powered_off": False, "right_powered_off": False}
    assert fake.coils[LEFT_KEY] is False and fake.coils[RIGHT_KEY] is False
