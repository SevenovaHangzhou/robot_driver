"""Advantech full machine (ELECTRI-239): one controller_manager with the chassis, the lift, both
arms, the wrist force sensors, the steering encoders and the head; the arms and chassis groups
switch modes independently."""

from copy import deepcopy
from functools import cache
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

from integ_composer.compose import compose
from integ_composer.schema.manifest_load import read_with_parts

PACKAGE = Path(__file__).resolve().parents[1]
RT = PACKAGE.parent
for owner in ("hw_ethercat", "hw_canopen", "hw_can_damiao"):
    sys.path.insert(0, str(RT / owner))
from hw_can_damiao import rt_control_renderer as HEAD
from hw_canopen import rt_control_renderer as CANOPEN
from hw_ethercat import rt_control_renderer as ETHERCAT

ARMS = [f"{side}_joint{index}" for side in ("right", "left") for index in range(1, 8)]
CHASSIS = [joint for n in range(1, 5) for joint in (f"wheel{n}_joint", f"steer{n}_joint")]


@pytest.fixture(scope="module")
def full(tmp_path_factory):
    runtime = tmp_path_factory.mktemp("advantech_full")
    lookup = {path.name: path for path in RT.iterdir() if path.is_dir()}
    lookup["robot_description"] = RT.parent / "description/robot_description"

    @cache
    def build(mock):
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(ETHERCAT, "_share", lambda: RT / "hw_ethercat")
            patch.setattr(CANOPEN, "_share", lambda: RT / "hw_canopen")
            patch.setattr(HEAD, "_share", lambda: RT / "hw_can_damiao")
            return compose(
                robot_variant="Alfa_V3",
                machine_unit="Alfa_V3-Advantech-01",
                physical_profile="advantech_full",
                control_scope="advantech_full",
                package_share=lambda name: str(lookup[name]),
                runtime_dir=runtime / ("mock" if mock else "real"),
                use_mock_hardware=mock,
            )

    # Composed is frozen, but its nested controller and lifecycle data are mutable.
    return lambda mock: deepcopy(build(mock))


@pytest.mark.parametrize("mock", [True, False])
def test_two_motion_groups_and_one_enable_state(full, mock):
    result = full(mock)
    manager = result.controllers["enable_manager"]["ros__parameters"]
    assert manager["motion_groups"] == ["arms", "base"]
    arms, base = manager["arms"], manager["base"]
    assert (arms["motion_controller"], arms["rolling_controller"]) == ("arms_jtc", "arms_rolling")
    assert arms["motion_joints"] == ARMS + ["updown"]
    assert arms["mode_service"] == "/rt/arms/set_control_mode"
    assert (base["motion_controller"], base["trajectory_controller"]) == (
        "swerve_controller",
        "base_wheel_jtc",
    )
    assert base["mode_service"] == "/rt/base/set_control_mode"
    assert base["mode_switch_joints"] == [f"wheel{n}_joint" for n in range(1, 5)]
    assert manager["companion_controllers"] == ["head_position_controller"]
    assert manager["handshake_devices"] == ["damiao_head_control"]
    # Chassis (two per batch), the lift, then the arms joint by joint; the head last.
    assert manager["enable_batch_sizes"] == [2, 2, 2, 2, 1] + [1] * 14
    # The arm drives have no mode display; the chassis and the lift confirm their startup mode.
    modes = dict(zip(manager["managed_joints"], manager["expected_modes"]))
    assert {joint: modes[joint] for joint in ARMS} == dict.fromkeys(ARMS, 0)
    assert modes["updown"] == 8
    assert {modes[f"wheel{n}_joint"] for n in range(1, 5)} == {9}
    assert {modes[f"steer{n}_joint"] for n in range(1, 5)} == {8}
    assert manager["emergency_stop_response"] is False
    # The Tongyi lift is stopped with Disable Voltage (0x0005), never Quick Stop (vendor 2026-11-22).
    assert manager["emergency_disable_voltage_joints"] == ["updown"]
    assert result.lifecycle["mode_controller_groups"] == [
        ["arms_jtc", "arms_rolling"],
        ["swerve_controller", "base_wheel_jtc"],
    ]


def test_trajectory_rolling_and_joint_states(full):
    result = full(mock=True)
    jtc = result.controllers["arms_jtc"]["ros__parameters"]
    assert jtc["joints"] == ARMS + ["updown"]
    assert jtc["joint_velocity_limits"][-1] == pytest.approx(0.1666)
    assert jtc["joint_acceleration_limits"][-1] == pytest.approx(0.4)
    assert jtc["action_name"] == "/rt/arms/follow_joint_trajectory"
    rolling = result.controllers["arms_rolling"]["ros__parameters"]
    assert rolling["joints"] == ARMS + ["updown"]
    assert rolling["buffer_capacity"] == 64
    assert rolling["position_margins"] == [0.0] * 15
    assert rolling["takeover_tolerances"][-1] == pytest.approx(0.002)
    assert rolling["splice_position_tolerances"][-1] == pytest.approx(0.04)
    assert rolling["splice_velocity_tolerances"][-1] == pytest.approx(0.004)
    assert rolling["stop_deceleration"][-1] == pytest.approx(0.8)
    assert rolling["stop_jerk"][-1] == pytest.approx(20.0)
    assert rolling["stop_groups"] == ["arms"] * 14 + ["lift"]
    assert rolling["low_water_guard_ms"] == 2
    states = result.controllers["joint_state_broadcaster"]["ros__parameters"]["joints"]
    assert states == ARMS + ["updown"] + CHASSIS + ["H1_joint", "H2_joint"]
    assert result.controller_order["active"][-1] == "enable_manager"
    assert {
        "left_wrist_force_sensor_broadcaster",
        "right_wrist_force_sensor_broadcaster",
        "wheel_observation_broadcaster",
    } <= set(result.controller_order["active"])


@pytest.mark.parametrize("mock", [True, False])
def test_head_command_velocity_limits(full, mock):
    result = full(mock)
    robot = ET.fromstring(result.robot_description)
    head = robot.findall("ros2_control[@name='damiao_head']/joint")
    limits = {
        joint.attrib["name"]: float(joint.findtext("param[@name='velocity_limit']"))
        for joint in head
    }
    assert limits == {"H1_joint": 0.2, "H2_joint": 0.3}
    assert result.controllers["enable_manager"]["ros__parameters"]["homing_budget_ms"] == 4037
    assert head[0].find("param[@name='home_position_rad']") is None
    pitch = {p.get("name"): float(p.text) for p in head[1].findall("param")}
    assert pitch["home_position_rad"] == 0.0
    assert pitch["home_stopped_velocity_rad_s"] == 0.03
    assert pitch["home_recovery_margin_rad"] == pytest.approx(0.08726646259971647)


def test_one_ethercat_system_covers_the_scanned_bus(full):
    result = full(mock=False)
    systems = {item["result"]["hardware_system_id"]: item["result"] for item in result.systems}
    assert set(systems) == {"ecat_arms", "canopen_swerve_encoders", "damiao_head"}
    topology = systems["ecat_arms"]["expected_topology"]
    assert topology["kind"] == "cia402_topology" and topology["preflight_required"] is True
    rings = sorted(item["ring_position"] for item in topology["responders"])
    assert rings == list(range(27))
    # Both arms hang off the sub-coupler (ring 10); it hangs off the main coupler's port 2.
    assert topology["branches"] == [
        {"main_esc_port": 3, "downstream": 11, "esc_ring_position": 10},
        {"main_esc_port": 1, "downstream": 19, "esc_ring_position": 10},
    ]
    assert topology["internal_ports"] == [{"main_esc_port": 2, "downstream": 10}]
    names = [sensor.attrib["name"] for sensor in systems["ecat_arms"]["sensors"]]
    assert names.count("ethercat_master") == 1 and names.count("ethercat_domain") == 1
    assert result.lifecycle["hardware_activation_order"] == [
        "canopen_swerve_encoders",
        "damiao_head",
        "ecat_arms",
    ]


def test_real_full_machine_starts_the_left_battery_bms_and_mock_does_not(full):
    real = full(mock=False)
    bms = next(p for p in real.lifecycle["optional_peripherals"] if p["name"] == "bms_can0")
    assert (bms["package"], bms["executable"]) == ("periph_bms", "bms_node")
    parameters = yaml.safe_load(real.files[bms["config_file"]])["/**"]["ros__parameters"]
    assert (parameters["can_interface"], parameters["can_bitrate"]) == ("can0", 250000)
    assert parameters["automatic_discharge_control"] is False
    for name, bus, side in (("bms_can0", "can0", "left"), ("bms_can1", "can1", "right")):
        entry = next(p for p in real.lifecycle["optional_peripherals"] if p["name"] == name)
        params = yaml.safe_load(real.files[entry["config_file"]])["/**"]["ros__parameters"]
        assert params["single_pack_per_bus"] is True
        assert params["can_interface"] == bus
        assert params["battery_state_topic"] == f"/rt/battery/{side}/state"
        assert (params["primary_bms_address"], params["secondary_bms_address"]) == (1, 2)
        assert params["automatic_discharge_control"] is False
    assert "optional_peripherals" not in full(mock=True).lifecycle


def test_real_full_machine_starts_the_vacuum_plc_io_and_mock_does_not(full):
    real = full(mock=False)
    plc = next(p for p in real.lifecycle["optional_peripherals"] if p["name"] == "plc_io_modbus")
    assert (plc["package"], plc["executable"]) == ("periph_plc_io", "plc_io_modbus")
    parameters = yaml.safe_load(real.files[plc["config_file"]])["plc_io_modbus"]["ros__parameters"]
    outputs = parameters["digital"]["outputs"]
    assert outputs["vacuum_pump_relay"]["second_do_address"] == 9
    assert outputs["vacuum_pump_relay"]["left_do_address"] == 9
    assert (
        outputs["vacuum_pump_relay"]["do_address"],
        outputs["left_vacuum_valve"]["do_address"],
        outputs["right_vacuum_valve"]["do_address"],
    ) == (8, 5, 4)
    sensors = parameters["analog"]["inputs"]
    assert (
        sensors["left_vacuum_sensor"]["register"],
        sensors["right_vacuum_sensor"]["register"],
    ) == (0, 1)
    # 4–20 mA transmitters read in uA: 4 mA ~ 0 kPa, +16 mA = -101 kPa, open loop (< 3.6 mA) invalid.
    for sensor in (sensors["left_vacuum_sensor"], sensors["right_vacuum_sensor"]):
        assert 3900 < sensor["raw_at_zero_kpa"] < 4300
        assert sensor["raw_at_full_scale"] - sensor["raw_at_zero_kpa"] == pytest.approx(16000)
        assert sensor["full_scale_kpa"] == -101.0
        assert (sensor["valid_raw_min"], sensor["valid_raw_max"]) == (3600, 21000)
    # DO1/DO2 are the right/left battery pack Key pulses (ELECTRI-270): no output may use them.
    assert not {1, 2} & {item["do_address"] for item in outputs.values()}
    keys = parameters["battery_keys"]
    assert keys["enabled"] and (keys["left"]["do_address"], keys["right"]["do_address"]) == (1, 2)
    assert keys["pulse_ms"] == 500 and keys["latch_file"].startswith("/")
    assert parameters["vacuum_system"]["configured"] is True
    assert parameters["pressure_system"]["configured"] is False
    assert "optional_peripherals" not in full(mock=True).lifecycle


def test_release_records_at_one_kilohertz_and_drives_align_first(full):
    real = full(mock=False)
    assert real.lifecycle["recorder_controllers"] == ["runtime_log_recorder"]
    assert real.controllers["runtime_log_recorder"]["ros__parameters"]["slots"] == 2000
    names = [p["name"] for p in real.lifecycle["optional_peripherals"]]
    assert names == ["bms_can0", "lpms_nav3", "bms_can1", "ultrasonic", "plc_io_modbus"]
    swerve = real.controllers["swerve_controller"]["ros__parameters"]
    assert swerve["drive_mode"] == "align_first"
    assert swerve["align_first_release"] == pytest.approx(0.017453292519943295)


@pytest.mark.parametrize("mock", [False, True])
def test_full_trajectory_changes_only_base_writer(shares, tmp_path, mock):
    original = full(shares, tmp_path, mock)
    candidate = compose(
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-Advantech-01",
        physical_profile="advantech_full",
        control_scope="advantech_full_trajectory",
        package_share=lambda name: str(shares[name]),
        runtime_dir=tmp_path / ("mock" if mock else "real"),
        use_mock_hardware=mock,
    )
    assert original.robot_description == candidate.robot_description
    for key in ("hardware_activation_order", "hardware", "optional_peripherals", "bus_locks"):
        assert original.lifecycle.get(key) == candidate.lifecycle.get(key)
    assert original.controller_order["active"] == candidate.controller_order["active"]
    assert candidate.controller_order["inactive"] == [
        "swerve_trajectory_controller" if n == "swerve_controller" else n
        for n in original.controller_order["inactive"]
    ]
    assert "swerve_controller" not in candidate.controllers
    params = candidate.controllers["swerve_trajectory_controller"]["ros__parameters"]
    assert params["command_mode"] == "trajectory"
    assert params["trajectory_clock_synchronized"] is False
    for name, values in original.controllers.items():
        if name not in ("controller_manager", "enable_manager", "swerve_controller"):
            assert candidate.controllers[name] == values
    old = original.controllers["enable_manager"]["ros__parameters"]
    new = candidate.controllers["enable_manager"]["ros__parameters"]
    assert new["base"]["motion_controller"] == "swerve_trajectory_controller"
    assert new["homing_budget_ms"] == old["homing_budget_ms"]
    assert new["arms"] == old["arms"]


@pytest.mark.parametrize("base, old, new", [
    ("missing", "base", "trajectory"),
    ("full", "missing", "trajectory"),
    ("full", "base", "active"),
    ("full", "base", "arms"),
])
def test_scope_variant_rejects_missing_or_colliding_writers(tmp_path, base, old, new):
    path = tmp_path / "manifest.yaml"
    path.write_text(yaml.safe_dump({
        "scopes": {"full": {
            "controller_order": {"inactive": ["base", "arms"], "active": ["active"]},
            "controller_parameter_bindings": {"base": {}},
        }},
        "scope_variants": {"candidate": {"base": base, "replace": old, "with": new}},
    }))
    with pytest.raises(ValueError, match="variant base|controller replacement"):
        read_with_parts(path)
