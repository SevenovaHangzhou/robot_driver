"""The real plc_io_modbus node against an in-process Modbus TCP server (no hardware)."""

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
import robot_interfaces_qos
from robot_rt_control_interfaces.msg import SensorStatus, SensorStatusArray
from robot_rt_control_interfaces.srv import SetEnabled
from robot_system_interfaces.msg import ErrorCode
from rt_control_interfaces.msg import PlcIoState
from rt_control_interfaces.srv import SetVacuumSpeed
from std_msgs.msg import UInt8
from std_srvs.srv import Trigger
from sensor_msgs.msg import FluidPressure

PUMP, SECOND, LEFT, RIGHT = 8, 9, 5, 4
LEFT_AI, RIGHT_AI = 0, 1


class FakePlc:
    """FC01 read coils, FC05 write coil, FC04 read input registers; one shared memory map."""

    def __init__(self):
        self.coils = {PUMP: False, SECOND: False, LEFT: False, RIGHT: False}
        self.writes = []
        self.stuck = False
        self.exceptions = set()
        self.samples = []
        self.registers = {LEFT_AI: 1000, RIGHT_AI: 1000}  # 0 kPa
        self.outputs = {0: 0, 1: 0}
        self.ao_reads = []
        self.ao_updates = {}
        self.ao_delay = 0.0
        self.ao_stuck = False
        self.disconnect_after_write = False
        self.ao_read_delay = 0.0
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
                if function in self.exceptions:
                    body = bytes([function | 0x80, 3])
                elif function == 1:
                    bits = sum(int(self.coils[address + i]) << i for i in range(value))
                    body = bytes([1, 1, bits])
                elif function == 15:
                    self.writes.append(pdu)
                    assert address == PUMP and value == 2 and pdu[5:] in (b'\x01\x03', b'\x01\x00')
                    self.coils[PUMP] = bool(pdu[6] & 1)
                    if not self.stuck:
                        self.coils[SECOND] = bool(pdu[6] & 2)
                    body = pdu[:5]
                elif function == 5:
                    self.writes.append(pdu)
                    self.coils[address] = value == 0xFF00
                    body = pdu[:5]
                elif function == 4:
                    body = bytes([4, 2]) + struct.pack(">H", self.registers[address])
                elif function == 3:
                    self.ao_reads.append((time.monotonic(), address, value))
                    if self.ao_read_delay:
                        time.sleep(self.ao_read_delay)
                    for channel, (due, raw) in list(self.ao_updates.items()):
                        if time.monotonic() >= due:
                            self.outputs[channel] = raw
                            del self.ao_updates[channel]
                    body = bytes([3, 2 * value]) + b''.join(
                        struct.pack('>H', self.outputs[address + i]) for i in range(value))
                elif function == 6:
                    self.writes.append(pdu)
                    if not self.ao_stuck:
                        self.ao_updates[address] = (time.monotonic() + self.ao_delay, value)
                    body = pdu[:5]
                else:
                    body = bytes([function | 0x80, 1])
                connection.sendall(struct.pack(">HHHB", tid, 0, len(body) + 1, unit) + body)
                if function == 6 and self.disconnect_after_write:
                    self.ao_updates.clear()
                    self.outputs[address] = 10000  # simulate the module's own fallback
                    return


# One node process for the module: a second DDS participant started right after the first exits
# is not reliably discovered in CI sandboxes.
@pytest.fixture(scope="module", params=[(True, True, True), (False, True, True), (True, False, False)])
def plc(request, tmp_path_factory):
    pressure_configured, right_control, paired = request.param
    fake = FakePlc()
    parameters = {
        "digital.module.host": "127.0.0.1",
        "digital.module.port": fake.port,
        "analog.module.host": "127.0.0.1",
        "analog.module.port": fake.port,
        "analog_speed.module.host": "127.0.0.1",
        "analog_speed.module.port": fake.port,
        "vacuum_system.configured": True,
        "pressure_system.configured": pressure_configured,
        "vacuum_system.right_valve_control_enabled": right_control,
        "digital.outputs.vacuum_pump_relay.do_address": PUMP,
        "digital.outputs.left_vacuum_valve.do_address": LEFT,
        "digital.outputs.right_vacuum_valve.do_address": RIGHT,
        "analog.inputs.left_vacuum_sensor.register": LEFT_AI,
        "analog.inputs.left_vacuum_sensor.sensor_id": "ZSE30A-left",
        "analog.inputs.right_vacuum_sensor.register": RIGHT_AI,
        "analog.inputs.right_vacuum_sensor.sensor_id": "ZSE30A-right",
        "analog_speed.outputs.left_pump_speed.register": 0,
        "analog_speed.outputs.right_pump_speed.register": 1,
        "analog_speed.outputs.pump_speed.max_voltage": 5.0,
        "analog_speed.outputs.pump_speed.max_raw": 10000,
        "poll_period": 0.05,
    }
    if not pressure_configured:
        for side in ("left", "right"):
            parameters[f"analog.inputs.{side}_vacuum_sensor.register"] = -1
            parameters[f"analog.inputs.{side}_vacuum_sensor.sensor_id"] = "TBD"
    fake.paired = paired
    if fake.paired:
        parameters['digital.outputs.vacuum_pump_relay.second_do_address'] = SECOND
        parameters['digital.outputs.vacuum_pump_relay.left_do_address'] = SECOND
    fake.pressure_configured = pressure_configured
    arguments = [item for key, value in parameters.items() for item in ("-p", f"{key}:={value}")]
    executable = Path(get_package_prefix("periph_plc_io")) / "lib/periph_plc_io/plc_io_modbus"
    fake.log = tmp_path_factory.mktemp('plc') / 'node.log'
    with fake.log.open('w') as log:
        node = subprocess.Popen([str(executable), '--ros-args', *arguments], stdout=log,
                                stderr=subprocess.STDOUT, env=os.environ.copy())
    rclpy.init()
    try:
        peer = rclpy.create_node("plc_test_peer")
        pressures, statuses = {"left": [], "right": []}, []
        peer.create_subscription(PlcIoState, '/plc/io_state', fake.samples.append, 10)
        fake.pump_states = []
        peer.create_subscription(UInt8, '/plc_io_modbus/pump/state', fake.pump_states.append, 1)
        starts = {side: peer.create_client(Trigger, f'/plc_io_modbus/pump/{side}/start')
                  for side in ('left', 'right')}

        def start(side):
            assert starts[side].wait_for_service(timeout_sec=2.0)
            future = starts[side].call_async(Trigger.Request())
            rclpy.spin_until_future_complete(peer, future, timeout_sec=5.0)
            return future.result()

        fake.start = start
        for side in pressures:
            peer.create_subscription(
                FluidPressure,
                f"/rt/vacuum/{side}/pressure",
                pressures[side].append,
                robot_interfaces_qos.state(),
            )
        peer.create_subscription(
            SensorStatusArray, "/rt/sensors/state", statuses.append, robot_interfaces_qos.state()
        )
        clients = {
            name: peer.create_client(SetEnabled, f"/rt/vacuum/{name}/set_enabled")
            for name in ("pump", "left_valve", "right_valve")
        }
        speed_clients = {
            name: peer.create_client(SetVacuumSpeed, f"/rt/vacuum/{name}_pump/set_speed")
            for name in ("left", "right")
        }

        def call(name, enabled, reason='test'):
            future = clients[name].call_async(SetEnabled.Request(enabled=enabled, reason=reason))
            rclpy.spin_until_future_complete(peer, future, timeout_sec=5.0)
            return future.result()

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(peer, timeout_sec=0.02)

        assert clients['pump'].wait_for_service(timeout_sec=10.0)
        assert all(client.wait_for_service(timeout_sec=2.0) for client in speed_clients.values())
        assert clients['left_valve'].wait_for_service(timeout_sec=10.0)
        assert clients['right_valve'].wait_for_service(timeout_sec=2.0) == right_control
        spin(0.5)
        fake.speed_clients = speed_clients
        def set_speed(side, voltage):
            future = speed_clients[side].call_async(SetVacuumSpeed.Request(voltage=voltage))
            rclpy.spin_until_future_complete(peer, future, timeout_sec=5.0)
            return future.result()
        fake.set_speed = set_speed
        yield fake, call, spin, pressures, statuses
    finally:
        rclpy.shutdown()
        node.terminate()
        node.wait(timeout=10)


@pytest.mark.parametrize('second, left, key', [(10, 5, 1), (9, 9, 1), (9, 5, 9)])
def test_invalid_pair_fails_before_any_io(second, left, key, tmp_path):
    params = {
        'digital.module.host': '127.0.0.1',
        'analog.module.host': '127.0.0.1',
        'vacuum_system.configured': True,
        'pressure_system.configured': False,
        'digital.outputs.vacuum_pump_relay.do_address': PUMP,
        'digital.outputs.vacuum_pump_relay.second_do_address': second,
        'digital.outputs.left_vacuum_valve.do_address': left,
        'digital.outputs.right_vacuum_valve.do_address': RIGHT,
        'battery_keys.enabled': True,
        'battery_keys.left.do_address': key,
        'battery_keys.right.do_address': 2,
        'battery_keys.latch_file': str(tmp_path / 'latch.json'),
    }
    executable = Path(get_package_prefix('periph_plc_io')) / 'lib/periph_plc_io/plc_io_modbus'
    args = [arg for k, v in params.items() for arg in ('-p', f'{k}:={v}')]
    proc = subprocess.run([str(executable), '--ros-args', *args], capture_output=True, timeout=5)
    assert proc.returncode != 0 and b'second pump' in proc.stderr


def test_fault_snapshots_and_read_only_recovery(plc):
    fake, _, spin, _, _ = plc
    writes = list(fake.writes)
    offset = len(fake.log.read_text())
    try:
        fake.exceptions = {1, 4}
        spin(0.35)
        state = fake.samples[-1]
        assert not state.data_fresh and not state.pump_output_valid
        assert 'DI/DO: ' in state.error and 'Modbus exception code 3' in state.error
        assert ('AI/AO: ' in state.error) == fake.pressure_configured
        log = fake.log.read_text()[offset:]
        assert log.count('/plc/io_state fault last_valid={') == 1
        assert 'pump_output_valid: false' in log and 'Modbus exception code 3' in log
        fake.exceptions = {4}
        spin(0.25)
        assert fake.samples[-1].pump_output_valid
        assert fake.samples[-1].data_fresh != fake.pressure_configured
    finally:
        fake.exceptions.clear()
    spin(0.25)
    assert fake.samples[-1].data_fresh and not fake.samples[-1].error
    assert '/plc/io_state recovered' in fake.log.read_text()[offset:]
    assert fake.writes == writes


def test_pump_group_command_and_readback(plc):
    fake, call, spin, _, _ = plc
    assert not fake.writes
    if not fake.paired:
        assert call('pump', True).accepted and not fake.coils[SECOND]
        assert call('pump', False).accepted
        return
    assert call('pump', True, 'operator_web').accepted
    assert call('pump', True, 'robot_autonomy').accepted
    assert fake.writes == [bytes.fromhex('0f 0008 0002 01 03')]
    assert fake.coils[PUMP] and fake.coils[SECOND]
    if fake.pressure_configured:
        assert call('pump', False, 'operator_web').accepted
    else:
        assert not call('pump', False, 'operator_web').accepted
        assert fake.coils[PUMP] and fake.coils[SECOND]
        assert call('pump', False, 'manual').accepted
    assert fake.writes[-1] == bytes.fromhex('0f 0008 0002 01 00')
    assert not fake.coils[PUMP] and not fake.coils[SECOND]
    fake.stuck = True
    result = call('pump', True, 'robot_autonomy')
    assert not result.accepted and result.error.code == ErrorCode.RT_PLC_UNAVAILABLE
    spin(0.25)
    assert not fake.samples[-1].pump_output_valid and not fake.samples[-1].data_fresh
    assert len(fake.writes) == 3
    fake.stuck = False
    assert call('pump', True).accepted
    spin(0.2)
    assert fake.samples[-1].pump_output_valid and fake.samples[-1].vacuum_pump_on
    assert call('pump', False, 'manual').accepted


def test_start_one_preserves_peer_and_group_stop_guard(plc):
    fake, call, spin, _, _ = plc
    if not fake.paired:
        assert not fake.pump_states
        return
    for side, target, peer, mask in [('left', SECOND, PUMP, 1), ('right', PUMP, SECOND, 2)]:
        before = len(fake.writes)
        assert fake.start(side).success
        assert fake.coils[target] and not fake.coils[peer]
        assert fake.start(side).success
        assert fake.writes[before:] == [struct.pack('>BHH', 5, target, 0xFF00)]
        spin(0.25)
        assert fake.pump_states[-1].data == mask
        assert fake.samples[-1].pump_output_valid and fake.samples[-1].vacuum_pump_on
        assert fake.start('right' if side == 'left' else 'left').success
        assert fake.coils[PUMP] and fake.coils[SECOND]
        assert call('pump', False, 'manual').accepted
        assert not fake.coils[PUMP] and not fake.coils[SECOND]


def test_pump_stop_waits_for_released_valves_and_pressures(plc):
    fake, call, spin, _, _ = plc
    reply = call("pump", True)
    assert reply.accepted and reply.enabled and fake.coils[PUMP]
    assert reply.error.code == ErrorCode.SUCCESS
    assert call("left_valve", True).accepted and fake.coils[LEFT]
    refused = call("pump", False)
    assert not refused.accepted and refused.enabled and fake.coils[PUMP]
    assert fake.coils[SECOND] == fake.paired
    assert refused.error.code == ErrorCode.RT_POSSIBLE_LOAD_HELD
    assert call("left_valve", False).accepted
    if not fake.pressure_configured:
        refused = call("pump", False)
        assert not refused.accepted and fake.coils[PUMP]
        assert refused.error.code == ErrorCode.RT_POSSIBLE_LOAD_HELD
        assert "not configured" in refused.error.message
        return
    fake.registers[RIGHT_AI] = 1100  # -2.5 kPa: right side still holds vacuum
    spin(0.3)
    assert call("pump", False).error.code == ErrorCode.RT_POSSIBLE_LOAD_HELD
    fake.registers[RIGHT_AI] = 1000
    spin(0.3)
    stopped = call("pump", False)
    assert stopped.accepted and not stopped.enabled and not fake.coils[PUMP]


def test_pressure_is_gauge_pascal_and_invalid_samples_only_reach_the_sensor_state(plc):
    fake, _, spin, pressures, statuses = plc
    if not fake.pressure_configured:
        spin(0.3)
        assert not pressures["left"] and not pressures["right"]
        by_id = {s.sensor_id: s for s in statuses[-1].sensors}
        assert by_id["vacuum_outputs"].measurement_state == SensorStatus.MEASUREMENT_VALID
        for side in ("left", "right"):
            assert (
                by_id[f"{side}_vacuum_sensor"].measurement_state
                == SensorStatus.MEASUREMENT_NOT_CONFIGURED
            )
        return
    pressures["left"].clear()
    fake.registers[LEFT_AI] = 3000  # (3000 - 1000) * -101 / 4000 = -50.5 kPa
    fake.registers[RIGHT_AI] = 100  # below valid_raw_min 800
    spin(0.5)
    pressures["right"].clear()
    statuses.clear()
    spin(0.5)
    assert pressures["left"][-1].fluid_pressure == pytest.approx(-50500.0)
    assert pressures["left"][-1].header.frame_id == "left_vacuum_sensor"
    assert pressures["right"] == []
    assert 'right pressure: analog input outside configured valid range' in fake.samples[-1].error
    by_topic = {sensor.data_topic: sensor for sensor in statuses[-1].sensors}
    right = by_topic["/rt/vacuum/right/pressure"]
    assert right.measurement_state == SensorStatus.MEASUREMENT_INVALID
    assert right.error.code == ErrorCode.RT_SENSOR_INVALID and right.sensor_id == "ZSE30A-right"
    assert by_topic["/rt/vacuum/left/pressure"].measurement_state == SensorStatus.MEASUREMENT_VALID
    outputs = {sensor.sensor_id: sensor for sensor in statuses[-1].sensors}["vacuum_outputs"]
    assert outputs.measurement_state == SensorStatus.MEASUREMENT_VALID


def test_ao_idle_poll_and_recovery_never_write(plc):
    fake, _, spin, _, _ = plc
    before = list(fake.writes)
    fake.registers.update({LEFT_AI: 1000, RIGHT_AI: 1000})  # prior fault injection
    fake.outputs.update({0: 10000, 1: 2500})
    fake.ao_reads.clear()
    spin(1.7)
    reads = list(fake.ao_reads)
    assert len(reads) >= 3
    assert all((address, count) == (0, 2) for _, address, count in reads)
    assert (reads[-1][0] - reads[0][0]) / (len(reads) - 1) == pytest.approx(0.5, abs=0.1)
    state = fake.samples[-1]
    assert state.data_fresh
    assert state.left_pump_speed_valid and state.left_pump_speed_voltage == 5.0
    assert state.right_pump_speed_valid and state.right_pump_speed_voltage == 1.25
    fake.exceptions.add(3)
    try:
        spin(0.75)
        state = fake.samples[-1]
        assert not state.left_pump_speed_valid and not state.right_pump_speed_valid
        assert state.data_fresh
    finally:
        fake.exceptions.remove(3)
    fake.outputs.update({0: 10001, 1: 6000})
    spin(0.75)
    state = fake.samples[-1]
    assert not state.left_pump_speed_valid
    assert state.right_pump_speed_valid and state.right_pump_speed_raw == 6000
    assert fake.writes == before
    fake.outputs.update({0: 0, 1: 0})


def test_slow_ao_does_not_block_digital_feedback(plc):
    fake, _, spin, _, _ = plc
    fake.ao_read_delay = 0.4
    try:
        fake.ao_reads.clear()
        limit = time.monotonic() + 1.5
        while not fake.ao_reads and time.monotonic() < limit:
            spin(0.02)
        assert fake.ao_reads
        count = len(fake.samples)
        spin(0.25)
        assert len(fake.samples) > count and fake.samples[-1].pump_output_valid
    finally:
        fake.ao_read_delay = 0.0
    spin(0.5)


def test_ao_delayed_readback_and_mismatch_do_not_replay(plc):
    fake, _, spin, _, _ = plc
    before = len(fake.writes)
    fake.ao_delay = 0.25
    try:
        response = fake.set_speed('left', 1.5)
        assert response.accepted and response.raw == 3000
        fake.ao_stuck = True
        response = fake.set_speed('left', 2.0)
        assert not response.accepted and response.raw == 3000
        assert 'readback mismatch' in response.error.message
        assert not response.error.retryable
        spin(0.7)
        assert fake.samples[-1].left_pump_speed_raw == 3000
        assert fake.writes[before:] == [struct.pack('>BHH', 6, 0, v) for v in (3000, 4000)]
    finally:
        fake.ao_delay = 0.0
        fake.ao_stuck = False


def test_ao_disconnect_after_echo_reads_fallback_without_rewriting(plc):
    fake, _, spin, _, _ = plc
    before = len(fake.writes)
    fake.disconnect_after_write = True
    try:
        response = fake.set_speed('left', 1.0)
        assert not response.accepted and not response.error.retryable
    finally:
        fake.disconnect_after_write = False
    spin(1.1)
    assert fake.samples[-1].left_pump_speed_valid
    assert fake.samples[-1].left_pump_speed_voltage == 5.0
    assert fake.writes[before:] == [struct.pack('>BHH', 6, 0, 2000)]


def test_pump_speed_writes_configured_analog_channels(plc):
    fake, _, spin, _, _ = plc
    response = fake.set_speed('left', 2.5)
    assert response.accepted and response.raw == 5000
    assert response.voltage == pytest.approx(2.5)
    assert fake.outputs[0] == 5000
    response = fake.set_speed('right', 1.0)
    assert response.accepted and response.raw == 2000
    assert fake.outputs[1] == 2000
    spin(0.1)
    assert fake.samples[-1].left_pump_speed_valid
    assert fake.samples[-1].left_pump_speed_voltage == pytest.approx(2.5)
    assert fake.samples[-1].right_pump_speed_voltage == pytest.approx(1.0)


def test_pump_speed_rejects_out_of_range_without_write(plc):
    fake, _, _, _, _ = plc
    before = dict(fake.outputs)
    response = fake.set_speed('left', 5.1)
    assert not response.accepted and fake.outputs == before
