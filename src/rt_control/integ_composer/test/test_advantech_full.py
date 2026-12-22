"""Full-machine controller ownership, enable sequencing and hardware bindings."""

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
    def build(mock, scope):
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(ETHERCAT, "_share", lambda: RT / "hw_ethercat")
            patch.setattr(CANOPEN, "_share", lambda: RT / "hw_canopen")
            patch.setattr(HEAD, "_share", lambda: RT / "hw_can_damiao")
            return compose(
                robot_variant="Alfa_V3",
                machine_unit="Alfa_V3-Advantech-01",
                physical_profile="advantech_full",
                control_scope=scope,
                package_share=lambda name: str(lookup[name]),
                runtime_dir=runtime / ("mock" if mock else "real"),
                use_mock_hardware=mock,
            )

    # Composed is frozen, but its nested controller and lifecycle data are mutable.
    return lambda mock, scope="advantech_full": deepcopy(build(mock, scope))


@pytest.mark.parametrize("mock", [True, False])
def test_one_whole_body_motion_writer_and_one_enable_state(full, mock):
    result = full(mock)
    manager = result.controllers["enable_manager"]["ros__parameters"]
    writer = "whole_body_rolling_controller"
    assert manager["motion_groups"] == ["whole_body"]
    assert manager["whole_body"] == {"motion_controller": writer}
    assert manager["motion_fault_topic"] == f"/{writer}/fault_stop"
    assert result.lifecycle["motion_controllers"] == [writer, "head_position_controller"]
    assert writer not in result.lifecycle["lifecycle_controllers"]
    assert len(manager["managed_joints"]) == 23
    assert set(manager["managed_joints"]) == set(ARMS + ["updown"] + CHASSIS)
    assert manager["companion_controllers"] == ["head_position_controller"]
    assert manager["handshake_devices"] == ["damiao_head_control"]
    assert manager["enable_batch_sizes"] == [2, 2, 2, 2, 1] + [1] * 14
    modes = dict(zip(manager["managed_joints"], manager["expected_modes"]))
    assert {joint: modes[joint] for joint in ARMS} == dict.fromkeys(ARMS, 0)
    assert modes["updown"] == 8
    assert {modes[f"wheel{n}_joint"] for n in range(1, 5)} == {9}
    assert {modes[f"steer{n}_joint"] for n in range(1, 5)} == {8}
    assert manager["emergency_stop_response"] is False
    assert manager["emergency_disable_voltage_joints"] == ["updown"]
    assert "mode_controller_groups" not in result.lifecycle
    assert result.controller_order["inactive"] == [writer, "head_position_controller"]
    assert not {"arms_jtc", "arms_rolling", "swerve_controller", "base_wheel_jtc"} & set(result.controllers)
    assert result.controllers["controller_manager"]["ros__parameters"][writer]["type"] == (
        "ctrl_whole_body_rolling/WholeBodyRollingController"
    )


def test_whole_body_parameters_and_joint_states(full):
    result = full(mock=True)
    whole = result.controllers["whole_body_rolling_controller"]["ros__parameters"]
    assert whole["upper_joints"] == ARMS + ["updown"]
    assert whole["steering_joints"] == [f"steer{n}_joint" for n in range(1, 5)]
    assert whole["drive_joints"] == [f"wheel{n}_joint" for n in range(1, 5)]
    assert len(whole["steering_encoders"]) == 4
    assert whole["upper_joint_velocity_limits"][-1] == pytest.approx(0.1666)
    assert whole["upper_joint_acceleration_limits"][-1] == pytest.approx(0.4)
    assert whole["upper_stop_groups"] == ["arms"] * 14 + ["lift"]
    assert whole["upper_low_water_guard_ms"] == 2
    assert whole["upper_takeover_tolerances"][-1] == pytest.approx(0.002)
    assert whole["base_clock_synchronized"] is False
    assert whole["wheel_radius"] == [0.1] * 4
    assert whole["steering_to_yaw_sign"] == [-1.0] * 4
    assert whole["upper_buffer_capacity"] == 64
    assert whole["upper_position_margins"] == [0.0] * 15
    assert whole["upper_splice_position_tolerances"][-1] == pytest.approx(0.04)
    assert whole["upper_splice_velocity_tolerances"][-1] == pytest.approx(0.004)
    assert whole["upper_stop_deceleration"][-1] == pytest.approx(0.8)
    assert whole["upper_stop_jerk"][-1] == pytest.approx(20.0)
    assert whole["base_max_angular_speed"] == pytest.approx(1.5)
    assert whole["base_max_body_jerk"] == pytest.approx(4.0)
    assert whole["base_max_linear_speed"] == pytest.approx(1.2)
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


def test_release_records_at_one_kilohertz_with_rolling_limits(full):
    real = full(mock=False)
    assert real.lifecycle["recorder_controllers"] == ["runtime_log_recorder"]
    assert real.controllers["runtime_log_recorder"]["ros__parameters"]["slots"] == 2000
    names = [p["name"] for p in real.lifecycle["optional_peripherals"]]
    assert names == ["bms_can0", "lpms_nav3", "bms_can1", "ultrasonic", "plc_io_modbus"]
    whole = real.controllers["whole_body_rolling_controller"]["ros__parameters"]
    assert whole["base_max_angular_speed"] == pytest.approx(1.5)
    assert whole["base_max_body_jerk"] == pytest.approx(4.0)


def test_full_trajectory_scope_is_removed(full):
    with pytest.raises(ValueError, match="Scope is not allowed"):
        full(mock=True, scope="advantech_full_trajectory")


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
