"""Chassis composition and synthetic sample B; no CAN or EtherCAT devices."""

from copy import deepcopy
from functools import partial
from pathlib import Path
import runpy
import shutil
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

from integ_composer.compose import compose
from integ_composer.artifact import load_artifact, write_artifact
from integ_composer.renderer_registry import render_checked
from integ_composer.schema.cross_checks import merge_systems
from integ_composer.schema.primitives import load_yaml
from integ_composer.schema.manifest_load import read_with_parts

PACKAGE = Path(__file__).resolve().parents[1]
RT = PACKAGE.parent
for owner in ("hw_ethercat", "hw_canopen", "hw_can_damiao"):
    sys.path.insert(0, str(RT / owner))
from hw_ethercat import rt_control_renderer as ETHERCAT
from hw_ethercat.kinco_renderer import conversion_factors
from hw_canopen import rt_control_renderer as CANOPEN
from hw_can_damiao import rt_control_renderer as HEAD


@pytest.fixture
def shares(monkeypatch):
    monkeypatch.setattr(ETHERCAT, "_share", lambda: RT / "hw_ethercat")
    monkeypatch.setattr(CANOPEN, "_share", lambda: RT / "hw_canopen")
    monkeypatch.setattr(HEAD, "_share", lambda: RT / "hw_can_damiao")
    lookup = {path.name: path for path in RT.iterdir() if path.is_dir()}
    lookup["robot_description"] = RT.parent / "description/robot_description"
    return lookup


def arguments(shares):
    config = shares["hwcfg_machines"]
    path = config / "units/Alfa_V3-Advantech-01/deployment.yaml"
    return dict(
        robot_variant=load_yaml(path)["robot_variant"],
        machine_unit=path.parent.name,
        physical_profile="chassis_only",
        control_scope="chassis_only",
        package_share=lambda name: str(shares[name]),
    )


@pytest.mark.parametrize("mock", [True, False])
def test_pid_feedback_is_opt_in_and_recorded_with_matching_preflight(shares, tmp_path, mock):
    data = tmp_path / "machine_config"
    shutil.copytree(shares["hwcfg_machines"], data)
    shares["hwcfg_machines"] = data
    runtime = tmp_path / "out"
    deploy_path = data / "units/Alfa_V3-Advantech-01/deployment.yaml"
    deployment = load_yaml(deploy_path)
    # The Advantech deployment records by default; compare against the recorder-less layout.
    assert deployment.pop("runtime_log_recorder") == {"enabled": True, "slots": 2000}
    deploy_path.write_text(yaml.safe_dump(deployment, sort_keys=False))
    module_path = data / "machines/Alfa_V3/swerve_chassis.yaml"
    module = load_yaml(module_path)
    # The Advantech chassis enables it (Flash-saved layout); compare against the opt-out layout.
    assert module["spec"]["pid_feedback"] is True
    module["spec"]["pid_feedback"] = False
    module_path.write_text(yaml.safe_dump(module, sort_keys=False))
    before = compose(**arguments(shares), runtime_dir=runtime, use_mock_hardware=mock)
    module["spec"]["pid_feedback"] = True
    module_path.write_text(yaml.safe_dump(module, sort_keys=False))
    deployment["runtime_log_recorder"] = {"enabled": True, "slots": 2000}
    deploy_path.write_text(yaml.safe_dump(deployment, sort_keys=False))
    after = compose(**arguments(shares), runtime_dir=runtime, use_mock_hardware=mock)
    fields = after.controllers["runtime_log_recorder"]["ros__parameters"]["interfaces"]
    pid_states = {
        "current_actual_raw",
        "torque_actual_raw",
        "dc_link_voltage_raw",
        "internal_limit_active",
        "sent_position",
    }
    robot = ET.fromstring(after.robot_description)
    joints = robot.find("ros2_control").findall("joint")
    assert len(joints) == 8
    for joint in joints:
        name = joint.attrib["name"]
        expected_states = (
            pid_states if name.startswith("wheel") else pid_states - {"torque_actual_raw"}
        )
        assert {f"{name}/{field}" for field in expected_states} <= set(fields)
        states = {item.get("name"): item for item in joint.findall("state_interface")}
        assert states.keys() & pid_states == expected_states
        for field in expected_states:
            assert states[field].find("param[@name='initial_value']") is None
        if mock:
            assert states["status_word"].findtext("param[@name='initial_value']") == "64"
            mode = states["mode_of_operation_display"].findtext("param[@name='initial_value']")
            assert mode == ("9" if name.startswith("wheel") else "8")
        for command in joint.findall("command_interface"):
            if command.get("name") in ("position", "velocity"):
                assert command.findtext("param[@name='initial_value']") == "nan"
        assert (f"{name}/torque_actual_raw" in fields) == name.startswith("wheel")
        current = yaml.safe_load(after.files[name + ".yaml"])
        previous = yaml.safe_load(before.files[name + ".yaml"])
        assert current["rpdo"] == previous["rpdo"]
        assert current["tpdo"][0] == previous["tpdo"][0]
        assert len(current["tpdo"]) == 2
        assert current["tpdo"][1]["index"] == 0x1A01
        assert current["kinco_cyclic_mode"].pop("pid_feedback") is True
        assert current["kinco_cyclic_mode"].pop("pid_torque_feedback") == name.startswith("wheel")
        assert current["kinco_cyclic_mode"] == previous["kinco_cyclic_mode"]
    if not mock:
        ecat = next(
            s["result"] for s in after.systems if s["result"]["hardware_system_id"] == "ecat_arms"
        )
        checks = ecat["expected_topology"]["pdo_checks"]
        assert len(checks) == 8
        for check in checks:
            assert check["objects"]["0x1C13"] == [0x1A00, 0x1A01]
            expected = [0x60780010, 0x60790020]
            if check["ring_position"] % 2 == 0:
                expected.insert(1, 0x60770010)
            assert check["objects"]["0x1A01"] == expected
    # Turning it off restores the exact opt-out composition, including calibration IDs.
    module["spec"]["pid_feedback"] = False
    module_path.write_text(yaml.safe_dump(module, sort_keys=False))
    deployment.pop("runtime_log_recorder")
    deploy_path.write_text(yaml.safe_dump(deployment, sort_keys=False))
    restored = compose(**arguments(shares), runtime_dir=runtime, use_mock_hardware=mock)
    assert before.files == restored.files


def test_chassis_mock_has_eight_axes_and_four_read_only_encoders(shares, tmp_path):
    result = compose(**arguments(shares), runtime_dir=tmp_path / "out")
    systems = ET.fromstring(result.robot_description).findall("ros2_control")
    assert len(systems) == 2
    assert [len(system.findall("joint")) for system in systems] == [8, 0]
    assert len(systems[1].findall("sensor")) == 4
    assert not systems[1].findall(".//command_interface")
    bus = yaml.safe_load(result.files["canopen_bus.yaml"])
    manifest = read_with_parts(
        next((shares["hwcfg_machines"] / "machines").glob("*/manifest.yaml"))
    )
    assert manifest["layout"]["ethercat"]["cycle_hz"] == 1000
    assert bus["master"]["sync_period"] == manifest["layout"]["canopen"]["sync_period_us"]
    assert (
        result.controllers["controller_manager"]["ros__parameters"]["update_rate"]
        == manifest["layout"]["ethercat"]["cycle_hz"]
    )
    binding = load_yaml(next((shares["hwcfg_machines"] / "machines").glob("*/controllers.yaml")))[
        "controllers"
    ]["swerve_chassis"]
    assert binding["required_state_modules"] == ["swerve_encoders"]
    assert result.controller_order["inactive"] == [binding["name"], "base_wheel_jtc"]
    assert all(
        "control_word" in [child.attrib["name"] for child in joint.findall("command_interface")]
        for joint in systems[0].findall("joint")
    )


def test_advantech_unit_composes_real_chassis_with_owner_preflight_plan(shares, tmp_path):
    result = compose(**arguments(shares), runtime_dir=tmp_path / "real", use_mock_hardware=False)
    systems = {
        system["result"]["hardware_system_id"]: system["result"] for system in result.systems
    }
    ecat = systems["ecat_arms"]["expected_topology"]
    assert ecat["preflight_required"] and ecat["ethercat_mac"] == "cc:82:7f:c4:d3:0f"
    # Advantech 2026-11-22: the chassis follows the main coupler and the lift (rings 2..9).
    assert [check["ring_position"] for check in ecat["pdo_checks"]] == list(range(2, 10))
    # The artifact loader accepts string keys only (2026-11-05 Advantech: real start rejected).
    saved = tmp_path / "topology.yaml"
    saved.write_text(yaml.safe_dump(ecat))
    assert load_yaml(saved)["pdo_checks"][0]["objects"]["0x1A00"] == [
        0x60410010,
        0x60640020,
        0x606C0020,
        0x60610008,
        0x26010010,
        0x26020010,
    ]
    assert [window["ring_position"] for window in ecat["position_windows"]] == [3, 5, 7, 9]
    # ELECTRI-254: only the drive wheels admit 0x7122 at startup, marked for the automatic reset.
    axes = {axis["ring_position"]: axis for axis in ecat["axes"]}
    for ring in range(2, 10):
        codes = [0x7122] if ring % 2 == 0 else []
        assert (axes[ring]["allowed_errors"], axes[ring]["auto_reset_errors"]) == (codes, codes)
    can = systems["canopen_swerve_encoders"]
    bundle = "/var/lib/rt-control/canopen/Alfa_V3-Advantech-01"
    assert can["hardware_params"]["bus_config"] == bundle + "/bus.yml"
    # ZLG PCIe card (user 2026-11-05): encoders and IMU on can3, no USB serial to check.
    assert can["expected_topology"]["can_interface"] == "can3"
    assert can["expected_topology"]["can_usb_serial"] is None
    bus = yaml.safe_load(result.files["canopen_bus.yaml"])
    assert bus["options"]["dcf_path"] == bundle and bus["master"]["baudrate"] == 500
    assert bus["steering_encoder_1"]["dcf"] == "steering_encoder_1.eds"
    # module_1 carries node 14 (hw-config-20261122-05).
    assert bus["steering_encoder_1"]["tpdo"][2]["cob_id"] == 0x80000280 + 14
    diagnostics = yaml.safe_load(result.files["diagnostics.yaml"])
    drives = [device for device in diagnostics["devices"] if device["role"] == "drive"]
    assert len(drives) == 8 and {d["fault_table"] for d in drives} == {"kinco_fd"}
    assert {d["motor_encoder_type"] for d in drives} == {"magnetic", "incremental"}
    assert all(set(d["state"]) >= {"error_word_1", "error_word_2"} for d in drives)
    assert diagnostics["fault_tables"]["kinco_fd"]["read"][0]["object"] == "0x2601"
    lifecycle = result.lifecycle
    assert lifecycle["host"]["rt_cpu"] == 6
    assert 6 not in lifecycle["host"]["housekeeping_cpus"]
    assert lifecycle["bus_locks"] == ["can-can3", "ethercat-master-0"]


@pytest.mark.parametrize("scope", ["chassis_only", "advantech_full"])
@pytest.mark.parametrize("mock", [False, True])
def test_wheel_observations_bind_the_swerve_wiring_geometry_and_calibration(
    shares, tmp_path, scope, mock
):
    selection = {**arguments(shares), "physical_profile": scope, "control_scope": scope}
    result = compose(**selection, runtime_dir=tmp_path / "artifact", use_mock_hardware=mock)
    params = result.controllers["wheel_observation_broadcaster"]["ros__parameters"]
    swerve = result.controllers["swerve_controller"]["ros__parameters"]
    for name in (
        "steering_joints",
        "drive_joints",
        "steering_encoders",
        "module_x",
        "module_y",
        "wheel_radius",
        "steering_to_yaw_sign",
        "feedback_timeout",
    ):
        assert params[name] == swerve[name], name
    # Module order follows the verified Advantech calibration (#326).
    assert params["module_x"] == [0.305, 0.305, -0.305, -0.305]
    assert params["module_y"] == [0.305, -0.305, 0.305, -0.305]
    assert params["steering_joints"] == [f"steer{i}_joint" for i in range(1, 5)]
    assert params["drive_joints"] == [f"wheel{i}_joint" for i in range(1, 5)]
    assert params["steering_encoders"] == [f"steering_encoder_{i}" for i in range(1, 5)]
    assert params["steering_to_yaw_sign"] == [-1.0] * 4
    assert result.controllers["base_wheel_jtc"]["ros__parameters"]["joints"] == (
        params["steering_joints"] + params["drive_joints"]
    )
    if not mock:
        robot = ET.fromstring(result.robot_description)
        hardware_joints = {
            joint.get("name"): joint for joint in robot.findall("ros2_control/joint")
        }
        # Renaming the corners must not reorder motor rings, zero captures or CAN sensors.
        for i, zero in enumerate((2243595, 2305367, 2341371, 2273576), 1):
            steering = hardware_joints[f"steer{i}_joint"]
            drive = hardware_joints[f"wheel{i}_joint"]
            assert int(steering.find("param[@name='ec_module.position']").text) == 2 * i + 1
            assert int(drive.find("param[@name='ec_module.position']").text) == 2 * i
            config = yaml.safe_load(result.files[f"steer{i}_joint.yaml"])["kinco_cyclic_mode"]
            assert config["position_offset_counts"] == zero
            # The model's mounting origins and control geometry must name the same corner.
            mount = robot.find(f"joint[@name='steer{i}_joint']")
            xyz = [float(v) for v in mount.find("origin").get("xyz").split()]
            parent = mount.find("parent").get("link")
            while parent != "base_footprint":
                ancestor = next(
                    j for j in robot.findall("joint") if j.find("child").get("link") == parent
                )
                origin = ancestor.find("origin")
                assert [float(v) for v in origin.get("rpy").split()] == [0, 0, 0]
                xyz = [v + float(offset) for v, offset in zip(xyz, origin.get("xyz").split())]
                parent = ancestor.find("parent").get("link")
            assert xyz[:2] == pytest.approx([params["module_x"][i - 1], params["module_y"][i - 1]])
        bus = yaml.safe_load(result.files["canopen_bus.yaml"])
        assert [bus[f"steering_encoder_{i}"]["node_id"] for i in range(1, 5)] == [14, 12, 11, 13]
    assert params["chassis_calibration_id"].startswith("swerve_chassis:sha256:")
    assert params["encoder_calibration_id"].startswith("swerve_encoders:sha256:")
    assert params["publish_rate"] == 100.0
    assert "wheel_observation_broadcaster" in result.controller_order["active"]
    manager = result.controllers["controller_manager"]["ros__parameters"]
    assert manager["wheel_observation_broadcaster"]["type"] == (
        "ctrl_wheel_observation_broadcaster/WheelObservationBroadcaster"
    )


def test_real_chassis_starts_the_receive_only_imu_and_mock_does_not(shares, tmp_path):
    real = compose(**arguments(shares), runtime_dir=tmp_path / "real", use_mock_hardware=False)
    assert real.lifecycle["optional_peripherals"] == [
        {
            "name": "lpms_nav3",
            "package": "periph_imu_lpms",
            "executable": "lpms_nav3_can_node",
            "config_file": "peripherals/lpms_nav3.yaml",
        }
    ]
    parameters = yaml.safe_load(real.files["peripherals/lpms_nav3.yaml"])["/**"]["ros__parameters"]
    assert (parameters["can_interface"], parameters["node_id"]) == ("can3", 1)
    assert parameters["imu_topic"] == "/rt/imu/data"
    mock = compose(**arguments(shares), runtime_dir=tmp_path / "mock")
    assert "optional_peripherals" not in mock.lifecycle
    assert "peripherals/lpms_nav3.yaml" not in mock.files


def test_calibration_id_changes_with_any_rendered_calibration_fact(shares, tmp_path):
    def identity(directory):
        result = compose(**arguments(shares), runtime_dir=directory)
        return result.controllers["wheel_observation_broadcaster"]["ros__parameters"]

    before = identity(tmp_path / "before")
    unit = shares["hwcfg_machines"] / "units/Alfa_V3-Advantech-01/swerve_calibration.yaml"
    copied = tmp_path / "hwcfg_machines"
    shutil.copytree(shares["hwcfg_machines"], copied)
    path = copied / unit.relative_to(shares["hwcfg_machines"])
    data = yaml.safe_load(path.read_text())
    data["spec"]["modules"][0]["steering_zero_counts"] += 1
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    shares["hwcfg_machines"] = copied
    after = identity(tmp_path / "after")
    assert after["chassis_calibration_id"] != before["chassis_calibration_id"]
    assert after["encoder_calibration_id"] == before["encoder_calibration_id"]


def test_real_chassis_without_deployment_bundle_is_rejected(shares, tmp_path):
    copied = dict(shares)
    copied["hwcfg_machines"] = tmp_path / "config"
    shutil.copytree(shares["hwcfg_machines"], copied["hwcfg_machines"])
    path = copied["hwcfg_machines"] / "units/Alfa_V3-Advantech-01/deployment.yaml"
    deployment = yaml.safe_load(path.read_text())
    deployment["canopen"]["bundle_dir"] = "TBD"
    path.write_text(yaml.safe_dump(deployment, sort_keys=False))
    with pytest.raises(ValueError, match="Missing real encoder facts.*bundle_dir"):
        compose(**arguments(copied), runtime_dir=tmp_path / "real", use_mock_hardware=False)


def test_kinco_position_and_velocity_roundtrips():
    dec = {"numerator": 512, "denominator": 1875}
    for counts in (4096, 65536):
        for ratio in (27.48, 140.0):
            for sign in (-1, 1):
                position, velocity = conversion_factors(counts, ratio, sign, dec)
                assert ((0.75 * position + 123) - 123) / position == pytest.approx(0.75)
                assert (-0.4 * velocity) / velocity == pytest.approx(-0.4)


def request_for_module(shares, name):
    config = shares["hwcfg_machines"]
    manifest = read_with_parts(next((config / "machines").glob("*/manifest.yaml")))
    entry = manifest["modules"][name]
    # The chassis lives on the Advantech bench unit; arm calibration on Alfa_V3-01.
    unit = (
        "Alfa_V3-Advantech-01"
        if entry["transport"] == "canopen" or name == "swerve_chassis"
        else "Alfa_V3-01"
    )
    deployment = load_yaml(config / f"units/{unit}/deployment.yaml")
    unit_dir = config / f"units/{unit}"
    return {
        "module": entry,
        "machine": load_yaml(config / entry["config_file"]),
        "devices": {reference: load_yaml(config / reference) for reference in entry["device_refs"]},
        "unit": load_yaml(unit_dir / entry.get("unit_file", f"{name}_zero.yaml")),
        "deployment": deployment,
        "robot_model": {"joint_limits": {}},
        "use_mock_hardware": True,
        "bus_cycle_hz": manifest["layout"]["ethercat"]["cycle_hz"],
        "runtime_dir": "/synthetic/output",
        "render_mode": "normal",
        "transport_layout": manifest["layout"][entry["transport"]],
    }


def test_sample_b_owner_adapter_and_read_only_contract(shares, monkeypatch):
    request = request_for_module(shares, "swerve_chassis")
    sample = load_yaml(PACKAGE / "test/fixtures/sample_b/machines/SyntheticB/mobile_fixture.yaml")
    template = request["machine"]["spec"]["axes"][0]
    request["machine"]["module"] = sample["module"]
    request["machine"]["spec"]["axes"] = [
        {
            **template,
            "role": axis["role"],
            "module_position": axis["physical_joint"].split("_")[-1],
            "robot_model_joint": axis["robot_model_joint"],
            "ring_position": axis["ring_position"],
            "direction": axis["direction"],
            "mode_of_operation": axis["mode_of_operation"],
            "interface_contract": "swerve_steering_csp"
            if axis["role"] == "steering"
            else "swerve_drive_csv",
        }
        for axis in sample["spec"]["axes"]
    ]
    request["module"]["actuator_count"] = len(sample["spec"]["axes"])

    def denied(*args, **kwargs):
        pytest.fail("Renderer performed a write or device command")

    monkeypatch.setattr(Path, "write_text", denied)
    result = render_checked(ETHERCAT, request, PACKAGE / "schema", shares["hwcfg_machines"])
    assert len(result["joints"]) == len(sample["spec"]["axes"])
    assert result["managed_joints"] == [
        axis["robot_model_joint"] for axis in sample["spec"]["axes"]
    ]
    encoders = request_for_module(shares, "swerve_encoders")
    sensor_result = render_checked(CANOPEN, encoders, PACKAGE / "schema", shares["hwcfg_machines"])
    assert not sensor_result["managed_joints"] and not sensor_result["joints"]
    encoders["use_mock_hardware"] = False
    encoders["deployment"] = {
        **encoders["deployment"],
        "can_interfaces": {"swerve_encoders": "TBD"},
    }
    with pytest.raises(ValueError, match="Missing real encoder facts"):
        CANOPEN.render(encoders)


def test_x9_merges_two_modules_and_rejects_parameter_conflict(shares):
    arm_request = request_for_module(shares, "arms")
    chassis_request = request_for_module(shares, "swerve_chassis")
    for position, axis in enumerate(chassis_request["machine"]["spec"]["axes"], start=18):
        axis["ring_position"] = position
    peers = [arm_request["machine"], chassis_request["machine"]]
    arm_request["peer_machines"] = chassis_request["peer_machines"] = peers
    combined = merge_systems(
        [
            ("synthetic_owner", ETHERCAT.render(arm_request)),
            ("synthetic_owner", ETHERCAT.render(chassis_request)),
        ]
    )
    assert len(combined) == 1 and len(combined[0]["result"]["joints"]) == 22
    assert len(combined[0]["result"]["expected_topology"]["responders"]) == 24
    health = [
        element
        for element in combined[0]["result"]["sensors"]
        if element.attrib["name"] == "ethercat_master"
    ]
    assert len(health) == 1
    assert health[0].find("state_interface[@name='slaves_responding']/param").text == "24"
    request = request_for_module(shares, "swerve_chassis")
    left, right = deepcopy(request), deepcopy(request)
    for current, suffix, positions in (
        (left, "first", range(1, 5)),
        (right, "second", range(5, 9)),
    ):
        current["machine"]["module"] = suffix
        current["module"]["actuator_count"] = 4
        current["machine"]["spec"]["axes"] = current["machine"]["spec"]["axes"][:4]
        for axis, position in zip(current["machine"]["spec"]["axes"], positions):
            axis["ring_position"] = position
            axis["mock_joint_name"] += "_" + suffix
            axis["robot_model_joint"] += "_" + suffix
    peers = [left["machine"], right["machine"]]
    left["peer_machines"] = right["peer_machines"] = peers
    a, b = ETHERCAT.render(left), ETHERCAT.render(right)
    merged = merge_systems([("synthetic_owner", a), ("synthetic_owner", b)])
    assert len(merged) == 1
    assert len(merged[0]["result"]["joints"]) == 8
    assert len(merged[0]["result"]["expected_topology"]["responders"]) == 8
    names = [element.attrib["name"] for element in merged[0]["result"]["sensors"]]
    assert len(names) == len(set(names))
    conflict = deepcopy(b)
    conflict["hardware_params"]["control_frequency"] += 1
    with pytest.raises(ValueError, match="Conflicting"):
        merge_systems([("synthetic_owner", a), ("synthetic_owner", conflict)])


def test_chassis_enable_policy_is_derived_from_module_mode_groups(shares, tmp_path):
    result = compose(**arguments(shares), runtime_dir=tmp_path / "out")
    params = result.controllers["enable_manager"]["ros__parameters"]
    steering = [f"steer{n}_joint" for n in range(1, 5)]
    drive = [f"wheel{n}_joint" for n in range(1, 5)]
    # Hardware (ring) order for managed joints; steering batches before drive batches.
    assert params["managed_joints"] == [j for pair in zip(drive, steering) for j in pair]
    assert params["enable_batch_joint_names"] == steering + drive
    assert params["enable_batch_sizes"] == [2, 2, 2, 2]
    assert params["expected_modes"] == [9, 8] * 4
    assert params["motion_groups"] == ["base"]
    assert params["base"]["motion_controller"] == "swerve_controller"
    assert params["ready_state_interfaces"] == [f"steering_encoder_{n}/ready" for n in range(1, 5)]
    assert params["ready_hold_time"] == 0.05
    assert params["motion_fault_topic"] == "/swerve_controller/fault_stop"
    assert result.controller_order == {
        "inactive": ["swerve_controller", "base_wheel_jtc"],
        "active": [
            "joint_state_broadcaster",
            "rt_internal_state_broadcaster",
            "wheel_observation_broadcaster",
            "enable_manager",
        ],
    }


def test_chassis_lifecycle_activates_state_sources_before_actuators(shares, tmp_path):
    result = compose(**arguments(shares), runtime_dir=tmp_path / "out")
    order = list(result.hardware_activation_order)
    assert order == ["canopen_swerve_encoders", "ecat_arms"]
    manager = result.controllers["controller_manager"]["ros__parameters"]
    assert manager["hardware_components_initial_state"] == {"unconfigured": order}
    lifecycle = yaml.safe_load(result.files["lifecycle.yaml"])
    assert lifecycle["hardware_activation_order"] == order
    assert lifecycle["motion_controllers"] == ["swerve_controller", "base_wheel_jtc"]
    # R-IN-23 switches between them; exactly one is active while enabled.
    assert lifecycle["mode_controller_groups"] == [["swerve_controller", "base_wheel_jtc"]]
    assert lifecycle["lifecycle_controllers"] == [
        "joint_state_broadcaster",
        "rt_internal_state_broadcaster",
        "wheel_observation_broadcaster",
        "enable_manager",
    ]
    names = {item["name"]: item for item in lifecycle["capabilities"]}
    assert names["chassis_velocity"]["topic"] == "/rt/base/cmd_vel"
    assert names["chassis_velocity"]["controller"] == "swerve_controller"
    assert names["enable"]["service"] == "/rt/enable"


def test_chassis_mode_switch_wires_the_wheel_trajectory_controller_and_drive_wheels(
    shares, tmp_path
):
    result = compose(**arguments(shares), runtime_dir=tmp_path / "real", use_mock_hardware=False)
    wheels = [f"wheel{n}_joint" for n in range(1, 5)]
    joints = [f"steer{n}_joint" for n in range(1, 5)] + wheels
    manager = result.controllers["enable_manager"]["ros__parameters"]["base"]
    assert manager["trajectory_controller"] == "base_wheel_jtc"
    assert manager["mode_service"] == "/rt/base/set_control_mode"
    assert manager["mode_switch_joints"] == wheels
    assert manager["motion_joints"] == joints
    jtc = result.controllers["base_wheel_jtc"]["ros__parameters"]
    assert jtc["joints"] == joints
    assert (jtc["action_name"], jtc["trajectory_topic"]) == (
        "/rt/base/follow_joint_trajectory",
        "/rt/base/joint_trajectory",
    )
    # Navigation limits in joint units: steering as configured, drive wheel speed over its radius.
    swerve = result.controllers["swerve_controller"]["ros__parameters"]
    radius = swerve["wheel_radius"]
    assert jtc["joint_velocity_limits"] == [swerve["max_steering_slew"]] * 4 + [
        swerve["max_wheel_speed"] / r for r in radius
    ]
    assert jtc["joint_acceleration_limits"] == [swerve["max_steering_acceleration"]] * 4 + [
        swerve["max_wheel_acceleration"] / r for r in radius
    ]
    assert jtc["joint_position_limits_upper"][:4] == [2.0943951023931953] * 4
    # Only the drive wheels switch at runtime; the steering drives stay fixed CSP.
    model = ET.fromstring(result.robot_description)
    switching = {
        joint.attrib["name"]
        for joint in model.iter("joint")
        for param in joint.findall("param")
        if param.attrib["name"] == "ec_module.mode_switching" and param.text == "true"
    }
    assert switching == set(wheels)


@pytest.mark.parametrize(
    "physical,scope,mock",
    [
        ("chassis_trajectory", "chassis_trajectory", True),
        ("advantech_full", "advantech_full_trajectory", False),
    ],
)
def test_rolling_speed_profiles_are_complete_and_bound_to_the_artifact(
    shares, tmp_path, monkeypatch, physical, scope, mock
):
    options = dict(
        arguments(shares), physical_profile=physical, control_scope=scope, use_mock_hardware=mock
    )
    expected = {k: v for k, v in options.items() if k != "package_share"}
    baseline = compose(**options, runtime_dir=tmp_path / "baseline")
    # Run the real CLI against isolated package shares; no launch or device access.
    monkeypatch.setattr(
        "integ_composer.artifact.write_artifact",
        partial(write_artifact, package_share=options["package_share"]),
    )
    main = runpy.run_path(str(PACKAGE / "scripts/compose_artifact"))["main"]
    root = tmp_path / "four-speeds"
    args = [
        "--output", str(root), "--speed-profile", "all",
        "--robot-variant", expected["robot_variant"], "--machine-unit", expected["machine_unit"],
        "--physical-profile", physical, "--control-scope", scope, "--mock" if mock else "--real",
    ]
    assert main(args) == 0
    with pytest.raises(SystemExit) as rejected:
        main(args)
    assert rejected.value.code == 2
    key = "swerve_trajectory_controller"
    caps = baseline.controllers[key]["ros__parameters"]
    for number, ratio in enumerate((0.5, 2 / 3, 5 / 6, 1.0), 1):
        profile = str(number)
        out = root / profile
        actual = load_artifact(out, **expected, speed_profile=profile)
        params = actual.controllers[key]["ros__parameters"]
        scaled = {
            "max_linear_speed": 1.2 * ratio,
            "max_angular_speed": 1.5 * ratio,
            "max_wheel_speed": 1.2 * ratio,
            "max_steering_slew": caps["max_steering_slew"] * ratio,
            "max_angular_acceleration": ratio,
            "max_linear_acceleration": 0.5 * ratio**2,
            "max_centripetal_acceleration": 0.5 * ratio**2,
            "max_steering_acceleration": caps["max_steering_acceleration"] * ratio**2,
            "max_body_jerk": 4.0 * ratio**3,
            "max_steering_jerk": caps["max_steering_jerk"] * ratio**3,
        }
        assert {k: params[k] for k in scaled} == pytest.approx(scaled, abs=1e-11)
        assert {k: v for k, v in params.items() if k not in scaled} == {
            k: v for k, v in caps.items() if k not in scaled
        }
        if number == 4:
            assert params == caps
        assert actual.controller_order == baseline.controller_order
        with pytest.raises(ValueError, match="speed_profile"):
            load_artifact(out, **expected)
        wrong = "2" if number == 1 else "1"
        with pytest.raises(ValueError, match=f"--speed-profile {wrong}"):
            load_artifact(out, **expected, speed_profile=wrong)


def test_speed_profile_never_falls_back_to_velocity_or_fast(shares, tmp_path):
    with pytest.raises(ValueError, match="speed_profile"):
        write_artifact(tmp_path / "velocity", **arguments(shares), speed_profile="2")
    with pytest.raises(ValueError, match="Unknown speed_profile"):
        write_artifact(tmp_path / "bad", **arguments(shares), speed_profile="5")
    assert not (tmp_path / "velocity").exists() and not (tmp_path / "bad").exists()


@pytest.mark.parametrize("mock", [False, True])
def test_trajectory_profile_artifact_preserves_calibration_and_mode_ownership(shares, tmp_path, mock):
    baseline = compose(
        **arguments(shares), runtime_dir=tmp_path / "trajectory", use_mock_hardware=mock
    )
    selected = {
        **arguments(shares),
        "physical_profile": "chassis_trajectory",
        "control_scope": "chassis_trajectory",
        "use_mock_hardware": mock,
    }
    directory = tmp_path / "trajectory"
    write_artifact(directory, **selected)
    expected_selection = {key: value for key, value in selected.items() if key != "package_share"}
    artifact = load_artifact(directory, **expected_selection)
    stored = yaml.safe_load((directory / "controllers.yaml").read_text())
    assert stored == artifact.controllers
    trajectory = stored["swerve_trajectory_controller"]["ros__parameters"]
    velocity = baseline.controllers["swerve_controller"]["ros__parameters"]
    overrides = {
        "command_mode": "trajectory",
        "max_linear_speed": 1.2,
        "max_angular_speed": 1.5,
        "max_wheel_speed": 1.2,
        "max_wheel_acceleration": 2.0,
        "max_wheel_jerk": 8.0,
        "max_linear_acceleration": 0.5,
        "max_linear_deceleration": 1.5,
        "max_angular_acceleration": 1.0,
        "max_centripetal_acceleration": 0.5,
        "max_body_jerk": 4.0,
        "max_braking_jerk": 6.0,
        "max_steering_slew": 1.0471975511965976,
        "max_steering_acceleration": 3.141592653589793,
        "max_steering_jerk": 7.853981633974483,
        "max_steering_braking_acceleration": 4.71238898038469,
        "max_steering_braking_jerk": 15.707963267948966,
        "trajectory_clock_synchronized": False,
        "trajectory_handoff_lead_s": 0.2,
        "trajectory_handoff_margin_s": 0.002,
        "max_update_period": 0.2,
        "trajectory_stopped_wheel_speed": 0.01,
        "trajectory_clock_jump_tolerance_s": 0.2,
        "trajectory_stopped_steering_rate": 0.05,
    }
    # Full parameter equality retains every untouched base value and every unit export,
    # not merely a sample geometry constant; real and mock both use the unit bindings.
    excluded = {"max_rotation_speed", "max_rotation_acceleration", "rotation_stop_speed",
                "rotation_stop_hold", "drive_mode", "align_first_threshold", "align_first_release",
                "alignment_threshold", "flip_hysteresis", "translation_heading_epsilon", "velocity_deadband"}
    assert trajectory == {key: value for key, value in {**velocity, **overrides}.items()
                          if key not in excluded}
    assert "trajectory_clock_error_bound_s" not in trajectory
    assert not excluded.intersection(trajectory)
    assert velocity.get("command_mode", "velocity") == "velocity"
    assert velocity["max_linear_speed"] == 1.0
    assert velocity["max_wheel_speed"] == 2.0
    assert "swerve_controller" not in stored
    assert stored["base_wheel_jtc"] == baseline.controllers["base_wheel_jtc"]
    assert stored["wheel_observation_broadcaster"] == baseline.controllers["wheel_observation_broadcaster"]
    assert artifact.robot_description == baseline.robot_description
    assert artifact.controller_order == {
        **baseline.controller_order,
        "inactive": ["swerve_trajectory_controller", "base_wheel_jtc"],
    }
    manager = stored["enable_manager"]["ros__parameters"]
    assert manager["expected_modes"] == [9, 8] * 4
    assert manager["base"]["motion_controller"] == "swerve_trajectory_controller"
    assert manager["base"]["trajectory_controller"] == "base_wheel_jtc"
    assert manager["motion_fault_topic"] == "/swerve_trajectory_controller/fault_stop"
    capabilities = artifact.lifecycle["capabilities"]
    assert [item for item in capabilities if item.get("controller") == "swerve_trajectory_controller"] == [
        {
            "name": "chassis_trajectory_command",
            "topic": "/rt/base/trajectory/command",
            "type": "robot_navigation_interfaces/msg/SwerveTrajectoryCommand",
            "controller": "swerve_trajectory_controller",
        },
        {
            "name": "chassis_trajectory_state",
            "topic": "/rt/base/trajectory/state",
            "type": "robot_rt_control_interfaces/msg/SwerveTrajectoryStateV2",
            "controller": "swerve_trajectory_controller",
        },
    ]
    assert not any(item["name"] == "chassis_velocity" for item in capabilities)
    assert any(item["name"] == "chassis_velocity" for item in baseline.lifecycle["capabilities"])
    with pytest.raises(ValueError, match="Artifact selection differs"):
        load_artifact(directory, **{**expected_selection, "control_scope": "chassis_only"})


def test_trajectory_scope_requires_explicit_profile_selection(shares, tmp_path):
    with pytest.raises(ValueError, match="Scope is not allowed"):
        compose(
            **{**arguments(shares), "control_scope": "chassis_trajectory"},
            runtime_dir=tmp_path / "out",
        )
