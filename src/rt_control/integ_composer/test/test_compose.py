"""Frozen old outputs and the new integration boundary; no hardware is accessed."""

from copy import deepcopy
import filecmp
import importlib.util
import math
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

from integ_composer.canonical import canonical_files
from integ_composer.compose import compose, preflight
from integ_composer.renderer_registry import project, render_checked, select_renderer
from integ_composer.schema.cross_checks import merge_systems
from integ_composer.schema.primitives import load_yaml, validate_data
from integ_composer.schema.manifest_load import read_with_parts

PACKAGE = Path(__file__).resolve().parents[1]
RT = PACKAGE.parent
GOLDEN = PACKAGE / "test/golden"
_SPEC = importlib.util.spec_from_file_location(
    "config_validator", PACKAGE / "scripts/validate_config_files.py"
)
VALIDATOR = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(VALIDATOR)
BASELINE = yaml.safe_load((GOLDEN / "manifest.yaml").read_text())
ARM_ACCELERATION_LIMITS = {
    f"{side}_joint{index}": math.radians(value)
    for side in ("left", "right")
    for index, value in enumerate([373.06, 373.06, 373.06, 498.41, 895.35, 895.35, 895.35], 1)
}
sys.path.insert(0, str(RT / "hw_ethercat"))
from hw_ethercat import rt_control_renderer as OWNER


@pytest.fixture
def shares(tmp_path, monkeypatch):
    data = tmp_path / "machine_config"
    shutil.copytree(RT / "hwcfg_machines", data)
    monkeypatch.setattr(OWNER, "_share", lambda: RT / "hw_ethercat")
    lookup = {path.name: path for path in RT.iterdir() if path.is_dir()}
    lookup["hwcfg_machines"] = data
    lookup["robot_description"] = RT.parent / "description/robot_description"
    return lookup


def materialize(result):
    """Compose is pure; the tests write its files to compare with frozen output trees."""
    for name, text in result.files.items():
        path = Path(result.runtime_dir) / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    return result


def inputs(shares, *, stationary=False, verified=False):
    data = shares["hwcfg_machines"]
    deployment_path = data / "units/Alfa_V3-01/deployment.yaml"
    deployment = load_yaml(deployment_path)
    manifest = read_with_parts(data / "machines" / deployment["robot_variant"] / "manifest.yaml")
    mode = "stationary_enable" if stationary else "normal"
    scope_name = next(
        name for name, scope in manifest["scopes"].items() if scope.get("render_mode") == mode
    )
    scope = manifest["scopes"][scope_name]
    profile = next(
        name
        for name, profile in manifest["profiles"].items()
        if scope_name in profile["allowed_scopes"]
    )
    if verified:
        old = load_yaml(GOLDEN / "verified_calibration.yaml")
        for name in scope["enabled_modules"]:
            module_path = data / manifest["modules"][name]["config_file"]
            module = load_yaml(module_path)
            module["verified"] = True
            by_name = {entry["joint_name"]: entry for entry in old["axes"]}
            for branch in module["spec"]["branches"].values():
                for axis in branch["axes"]:
                    if axis["robot_model_joint"] in by_name:
                        axis["direction"] = by_name[axis["robot_model_joint"]]["direction"]
            module_path.write_text(yaml.safe_dump(module, sort_keys=False))
    return dict(
        robot_variant=deployment["robot_variant"],
        machine_unit=deployment_path.parent.name,
        physical_profile=profile,
        control_scope=scope_name,
        package_share=lambda name: str(shares[name]),
    )


def sample_request(shares):
    """Explicit owner adapter for synthetic sample A; no production calibration."""
    request = load_yaml(PACKAGE / "test/conformance/render_request.yaml")
    arguments = inputs(shares)
    data = shares["hwcfg_machines"]
    manifest = read_with_parts(data / "machines" / arguments["robot_variant"] / "manifest.yaml")
    name = manifest["scopes"][arguments["control_scope"]]["enabled_modules"][0]
    source = load_yaml(data / manifest["modules"][name]["config_file"])
    axes = [
        {key: value for key, value in axis.items() if key != "role"}
        for axis in request["machine"]["spec"]["axes"]
    ]
    request["machine"]["spec"] = {
        "family": source["spec"]["family"],
        "extra_responders": [{**source["spec"]["extra_responders"][0], "ring_position": 0}],
        "branches": {"synthetic": {"connector": "synthetic", "main_esc_port": 3, "axes": axes}},
        "drive_profiles": source["spec"]["drive_profiles"],
        "branch_mapping_verified": True,
        "direction_status": "synthetic-only",
    }
    request["machine"]["verified"] = True
    family = load_yaml(data / manifest["modules"][name]["device_refs"][0])["family"]
    for device in request["devices"].values():
        device["family"] = family
    zeros = {
        item["robot_model_joint"]: item["zero_counts"] for item in request["unit"]["spec"]["axes"]
    }
    request["unit"]["spec"] = {
        "confirmed_by": "user",
        "captured_utc": "synthetic-only",
        "position_object": 0x6064,
        "external_transmission_ratio": 1.0,
        "axes": [
            {
                "ring_position": axis["ring_position"],
                "zero_counts": zeros[axis["robot_model_joint"]],
                "digital_outputs": 0,
            }
            for axis in axes
        ],
    }
    request["unit"]["verified"] = True
    request["deployment"] = load_yaml((data / "units/Alfa_V3-01/deployment.yaml"))
    return request


@pytest.mark.parametrize(
    "case", [name for name in BASELINE["cases"] if name.startswith(("arm-", "stationary-"))]
)
def test_frozen_files_are_exactly_equivalent(shares, tmp_path, case):
    facts = BASELINE["cases"][case]
    baseline = GOLDEN / case
    actual_files = {
        path.relative_to(baseline).as_posix() for path in baseline.rglob("*") if path.is_file()
    }
    assert actual_files == set(facts["outputs"]), "Frozen baseline file set changed"
    arguments = inputs(
        shares, stationary=case.startswith("stationary"), verified=not facts["use_mock_hardware"]
    )
    runtime = tmp_path / "runtime"
    result = materialize(compose(**arguments, runtime_dir=runtime, **facts_subset(facts)))
    assert load_yaml(runtime / "controllers.yaml") == result.controllers
    # File layout is explicit: three launch outputs and every remaining runtime file.
    snapshot = tmp_path / "snapshot"
    snapshot.mkdir()
    for path in runtime.rglob("*"):
        if not path.is_file():
            continue
        relative = path.relative_to(runtime)
        target = (
            snapshot / relative
            if relative.as_posix()
            in {"robot_description.xml", "controllers.yaml", "controller_order.yaml"}
            else snapshot / "runtime" / relative
        )
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
    expected = canonical_files(baseline, "<RUNTIME_DIR>", BASELINE["rename_map"])
    # ELECTRI-282 intentionally adds one sync-error limit write to the frozen arm profiles.
    for name, text in list(expected.items()):
        if name.startswith("runtime/") and name.endswith(".yaml"):
            profile = yaml.safe_load(text)
            if isinstance(profile, dict) and profile.get("vendor_id") == 1516597871:
                profile["sdo"].append(
                    {"index": 0x10F1, "sub_index": 2, "type": "uint16", "value": 18}
                )
                expected[name] = yaml.safe_dump(profile, sort_keys=True)
    # The historic baseline predates emergency-stop reception, the soft stop and the new
    # acceleration policy.
    expected_controllers = yaml.safe_load(expected["controllers.yaml"])
    expected_controllers["enable_manager"]["ros__parameters"].update(
        emergency_stop_response=True, emergency_stop_timeout_ms=0
    )
    for controller in expected_controllers.values():
        parameters = controller["ros__parameters"]
        if "open_loop_control" in parameters:
            parameters["soft_stop"] = True
        if "joint_acceleration_limits" in parameters:
            parameters["joint_acceleration_limits"] = [
                ARM_ACCELERATION_LIMITS[joint] for joint in parameters["joints"]
            ]
    expected["controllers.yaml"] = yaml.safe_dump(expected_controllers, sort_keys=True)
    actual = canonical_files(snapshot, runtime, BASELINE["rename_map"])
    assert set(expected) == set(actual), "Missing or extra output file"
    expected_dir, actual_dir = tmp_path / "canonical-old", tmp_path / "canonical-new"
    for directory, files in ((expected_dir, expected), (actual_dir, actual)):
        for relative, text in files.items():
            path = directory / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
    different = [
        name
        for name in expected
        if not filecmp.cmp(expected_dir / name, actual_dir / name, shallow=False)
    ]
    assert not different, f"Canonical output differences: {different}"
    assert result.controller_order == yaml.safe_load(
        (snapshot / "controller_order.yaml").read_text()
    )


@pytest.mark.parametrize("mock", [True, False])
def test_diagnostics_devices_name_only_rendered_state_interfaces(shares, tmp_path, mock):
    result = compose(
        **inputs(shares, stationary=not mock),
        runtime_dir=tmp_path / "runtime",
        use_mock_hardware=mock,
        jtc_only=False,
    )
    diagnostics = yaml.safe_load(result.files["diagnostics.yaml"])
    robot = ET.fromstring(result.robot_description)
    rendered = {
        f"{owner.attrib['name']}/{interface.attrib['name']}"
        for owner in robot.iter()
        if owner.tag in ("joint", "sensor", "gpio")
        for interface in owner.findall("state_interface")
    }
    devices = diagnostics["devices"]
    drives = [device["source"] for device in devices if device["role"] == "drive"]
    module = drives[0].split("/")[0]
    managed = result.controllers["enable_manager"]["ros__parameters"]["managed_joints"]
    assert set(drives) == {f"{module}/{joint}/drive" for joint in managed}
    assert [device["source"] for device in devices if device["role"] == "ethercat_master"] == [
        "ethercat/master0"
    ]
    for device in devices:
        assert set(device["state"].values()) <= rendered, device["source"]
        if "fault_table" in device:
            assert device["fault_table"] in diagnostics["fault_tables"]


def test_rolling_limits_use_urdf_velocity_and_acceleration_policy(shares, tmp_path):
    result = compose(
        **inputs(shares), runtime_dir=tmp_path / "runtime", use_mock_hardware=True, jtc_only=False
    )
    parameters = result.controllers["rolling_trajectory_controller"]["ros__parameters"]
    # robot_description eca5b04: eRob V3.44 output peak speeds, J1..J7 per arm (user 2026-11-22).
    peaks = dict(zip(range(1, 8), (75.0, 75.0, 75.0, 100.2, 180.0, 180.0, 180.0)))
    assert parameters["joint_velocity_limits"] == pytest.approx(
        [math.radians(peaks[int(joint[-1])]) for joint in parameters["joints"]]
    )
    assert parameters["joint_acceleration_limits"] == pytest.approx(
        [ARM_ACCELERATION_LIMITS[joint] for joint in parameters["joints"]]
    )
    assert all(
        lower < upper
        for lower, upper in zip(
            parameters["joint_position_lower"], parameters["joint_position_upper"]
        )
    )
    assert parameters["position_margin"] == 0.05


def facts_subset(facts):
    return {key: facts[key] for key in ("use_mock_hardware", "jtc_only")}


def test_real_calibration_rejected_while_mock_is_offline(shares, tmp_path, monkeypatch):
    arguments = inputs(shares)
    with pytest.raises(ValueError, match="calibration is not verified"):
        compose(**arguments, runtime_dir=tmp_path / "real", use_mock_hardware=False)
    monkeypatch.setattr(
        OWNER, "preflight", lambda *args, **kwargs: pytest.fail("Mock accessed preflight")
    )
    result = compose(**arguments, runtime_dir=tmp_path / "mock")
    preflight(result)
    assert not (tmp_path / "real").exists()


def test_required_tbd_rejects_real_and_mock_uses_no_guessed_scaling(shares, tmp_path):
    arguments = inputs(shares, verified=True)
    data = shares["hwcfg_machines"]
    manifest = read_with_parts(data / "machines" / arguments["robot_variant"] / "manifest.yaml")
    reference = manifest["modules"][
        manifest["scopes"][arguments["control_scope"]]["enabled_modules"][0]
    ]["device_refs"][0]
    path = data / reference
    device = load_yaml(path)
    device["output_encoder_counts_per_revolution"] = "TBD"
    path.write_text(yaml.safe_dump(device))
    with pytest.raises(ValueError, match="output_encoder_counts_per_revolution"):
        compose(**arguments, runtime_dir=tmp_path / "real", use_mock_hardware=False)
    compose(**arguments, runtime_dir=tmp_path / "mock")


def test_owner_conversion_roundtrip_and_reduction_ratio_independence(shares):
    for direction in (1, -1):
        factors = OWNER.position_factors(4096, direction, 123)
        counts = factors["command_offset"] + factors["command_factor"] * 0.75
        assert counts * factors["feedback_factor"] + factors["feedback_offset"] == pytest.approx(
            0.75
        )
    data = shares["hwcfg_machines"]
    manifest = read_with_parts(next((data / "machines").glob("*/manifest.yaml")))
    reference = manifest["modules"]["arms"]["device_refs"][0]
    device = {
        "family": load_yaml(data / reference)["family"],
        "output_encoder_counts_per_revolution": 4096,
        "reduction_ratio": "TBD",
    }
    assert OWNER.validate_device(device, render_mode="normal") == device
    with pytest.raises(ValueError, match="declares no position count field"):
        OWNER.validate_device({**device, "family": "unregistered"}, render_mode="normal")


def test_shared_system_conflicts_and_preflight_once(monkeypatch):
    result = load_yaml(PACKAGE / "test/conformance/render_result.yaml")
    # XML parts are irrelevant to this check; result identity and parameters are not.
    result.update(
        joints=[],
        sensors=[],
        gpios=[],
        runtime_files={},
        managed_joints=[],
        resource_claims=[],
        actuator_groups={},
    )
    result["expected_topology"] = {"preflight_required": True}
    mismatch = deepcopy(result)
    mismatch["hardware_params"]["control_frequency"] += 1
    with pytest.raises(ValueError, match="Conflicting"):
        merge_systems([("synthetic_owner", result), ("synthetic_owner", mismatch)])
    mismatch = deepcopy(result)
    mismatch["hardware_plugin"] += "_other"
    with pytest.raises(ValueError, match="Conflicting"):
        merge_systems([("synthetic_owner", result), ("synthetic_owner", mismatch)])
    systems = merge_systems([("synthetic_owner", result), ("synthetic_owner", result)])
    calls = []

    class Renderer:
        def preflight(self, topology, *, run=None):
            calls.append(topology)
            return []

    import importlib

    module = importlib.import_module("integ_composer.compose")
    monkeypatch.setattr(module, "select_renderer", lambda *args: Renderer())
    from integ_composer.model import Composed

    preflight(Composed("", {}, {}, Path("."), systems, False, {}, {}))
    assert len(calls) == 1


def test_data_files_pass_existing_validator(shares):
    root = shares["hwcfg_machines"]
    passed = VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)
    assert "PASS: machines/Alfa_V3/manifest.yaml (manifest.schema.json)" in passed
    assert any(line.startswith("PASS: units/") for line in passed)


def test_fault_tables_reject_duplicates_and_wrong_references(shares):
    root = shares["hwcfg_machines"]
    passed = VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)
    assert "PASS: devices/faults/zeroerr_erob.yaml (device_fault_table.schema.json)" in passed
    table_path = root / "devices/faults/kinco_fd.yaml"
    original = table_path.read_text()
    table = yaml.safe_load(original)
    table["faults"].append(deepcopy(table["faults"][-1]))
    table_path.write_text(yaml.safe_dump(table, allow_unicode=True))
    with pytest.raises(ValueError, match="duplicate fault entry"):
        VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)
    table["faults"].pop()
    table["faults"][0] = {**table["faults"][0], "object": "0x603F"}
    table_path.write_text(yaml.safe_dump(table, allow_unicode=True))
    with pytest.raises(ValueError, match="is not a 'bits' read object"):
        VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)
    table_path.write_text(original)
    device_path = root / "devices/kinco_smc60s_0040_fd124s.yaml"
    device_path.write_text(
        device_path.read_text().replace(
            "fault_table: devices/faults/kinco_fd.yaml", "fault_table: devices/zeroerr_erob70h.yaml"
        )
    )
    with pytest.raises(ValueError, match="is not a device_fault_table"):
        VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)
    other = root / "devices/kinco_smc80s_0075_fd134s.yaml"
    other.write_text(other.read_text().replace("motor_encoder_type: incremental\n", ""))
    device_path.write_text(
        device_path.read_text().replace(
            "fault_table: devices/zeroerr_erob70h.yaml", "fault_table: devices/faults/kinco_fd.yaml"
        )
    )
    with pytest.raises(ValueError, match="declare motor_encoder_type"):
        VALIDATOR.validate_machine_tree(root, PACKAGE / "schema", shares.__getitem__)


def test_sample_a_conformance_is_read_only_and_keeps_unknown_xml(shares, monkeypatch):
    request = sample_request(shares)
    before = deepcopy(request)
    import io

    open_read = io.open

    def guarded_open(file, mode="r", *args, **kwargs):
        if any(flag in mode for flag in "wax+") or "evidence" in Path(file).parts:
            pytest.fail("Renderer attempted a write or archive read")
        return open_read(file, mode, *args, **kwargs)

    monkeypatch.setattr(io, "open", guarded_open)

    def deny_write(*args, **kwargs):
        pytest.fail("Renderer attempted filesystem or device access")

    monkeypatch.setattr(Path, "write_text", deny_write)
    monkeypatch.setattr(OWNER.subprocess, "check_output", deny_write)
    result = render_checked(OWNER, request, PACKAGE / "schema", shares["hwcfg_machines"])
    assert request == before
    assert len(result["joints"]) == request["module"]["actuator_count"]
    assert [element.attrib["name"] for element in result["joints"]] == result["managed_joints"]
    first = result["joints"][0]
    first.tail = "unknown tail"
    with pytest.raises(ValueError, match="tail"):
        project(first)
    first.tail = None
    first.attrib["unknown_attribute"] = "preserve then reject"
    from jsonschema import ValidationError

    projection = {
        **result,
        "joints": [project(element) for element in result["joints"]],
        "sensors": [project(element) for element in result["sensors"]],
    }
    with pytest.raises(ValidationError):
        validate_data(
            projection,
            "render_result.schema.json",
            PACKAGE / "schema",
            shares["hwcfg_machines"],
        )


def test_sample_a_real_required_fact_and_verification(shares):
    request = sample_request(shares)
    request["use_mock_hardware"] = False
    request["machine"]["verified"] = False
    with pytest.raises(ValueError, match="not verified"):
        OWNER.render(request)
    request["machine"]["verified"] = True
    device = next(iter(request["devices"].values()))
    device["output_encoder_counts_per_revolution"] = "TBD"
    with pytest.raises(ValueError, match="output_encoder_counts_per_revolution"):
        OWNER.render(request)
    request["use_mock_hardware"] = True
    OWNER.render(request)


def test_stationary_preflight_preserves_old_checks_with_injected_cli(shares, monkeypatch):
    request = sample_request(shares)
    request["render_mode"] = "stationary_enable"
    request["machine"]["spec"]["branches"]["synthetic"]["axes"][0]["encoder_policy"] = "single_turn"
    topology = OWNER.render(request)["expected_topology"]
    calls = []
    error = {"value": 0}

    def run(command, **kwargs):
        calls.append(command)
        assert command[0] == "ethercat" and command[1] in {"master", "slaves", "upload"}
        if command[1] == "master":
            return f"Active: no\nSlaves: {len(topology['responders'])}\n"
        if command[1] == "slaves":
            blocks = []
            for identity in topology["responders"]:
                blocks.append(
                    f"=== Master {topology['master_id']}, Slave {identity['ring_position']} ===\n"
                    f"Vendor Id: {hex(identity['vendor_id'])}\nProduct code: {hex(identity['product_code'])}\n"
                    f"Revision number: {hex(identity['revision_number'])}\nState: PREOP\n"
                )
            first = topology["branches"][0]
            blocks[0] += f"  {first['main_esc_port']} MII up open yes {first['downstream']}\n"
            return "".join(blocks)
        index = int(command[-2], 16)
        position = int(command[command.index("-p") + 1])
        value = (
            64
            if index == 0x6041
            else error["value"]
            if index == 0x603F and position == topology["axes"][0]["ring_position"]
            else 0
        )
        return f"uint16 {value}\n"

    assert OWNER.preflight(topology, run=run) == []
    error["value"] = topology["axes"][0]["allowed_errors"][0]
    [declared] = OWNER.preflight(topology, run=run)
    assert declared["problem"] == "fault_code" and not declared["blocking"]
    error["value"] += 1
    [unqualified] = OWNER.preflight(topology, run=run)
    assert unqualified["blocking"] and "Unqualified error" in unqualified["detail"]
    assert calls


def test_renderer_api_rejected_before_invocation(monkeypatch):
    import importlib

    class Renderer:
        RENDERER_API_VERSION = 2

    monkeypatch.setattr(importlib, "import_module", lambda name: Renderer())
    with pytest.raises(ValueError, match="Unsupported renderer API"):
        select_renderer({"synthetic_transport": "synthetic_owner"}, "synthetic_transport")


def test_manifest_parts_split_one_mapping_but_never_repeat_an_entry(tmp_path):
    (tmp_path / "a.yaml").write_text("scopes:\n  one: {render_mode: normal}\n")
    (tmp_path / "b.yaml").write_text("scopes:\n  two: {render_mode: normal}\n")
    (tmp_path / "manifest.yaml").write_text("kind: manifest\nparts: [a.yaml, b.yaml]\n")
    assert sorted(read_with_parts(tmp_path / "manifest.yaml")["scopes"]) == ["one", "two"]
    (tmp_path / "b.yaml").write_text("scopes:\n  one: {render_mode: stationary_enable}\n")
    with pytest.raises(ValueError, match=r"repeats scopes: \['one'\]"):
        read_with_parts(tmp_path / "manifest.yaml")
    (tmp_path / "b.yaml").write_text("kind: other\n")
    with pytest.raises(ValueError, match="repeats kind"):
        read_with_parts(tmp_path / "manifest.yaml")


@pytest.mark.parametrize(
    "change",
    [
        {"batch_timeout": 0.0},
        {"fault_reset_timeout": 0.0},
        {"controller_switch_timeout": 0.0},
        {"service_result_timeout_ms": 0},
        {"enable_groups": [{"module": "bench_dual_arm", "mode_group": "csp", "batch_size": 4}]},
    ],
)
def test_enable_policy_schema_is_the_only_timing_and_batch_check(change):
    # enable_manager no longer re-checks these values (ARCHITECTURE §1.6).
    policy_dir = RT / "hwcfg_machines/machines/Alfa_V3/policies"
    policy = load_yaml(policy_dir / "Alfa_V3_bench_dual_arm_enable_policy.yaml")
    schema_dir = RT / "ctrl_enable_manager/schema"
    validate_data(policy, "enable_policy.schema.json", schema_dir, policy_dir)
    with pytest.raises(Exception, match="(less than|greater than)"):
        validate_data({**policy, **change}, "enable_policy.schema.json", schema_dir, policy_dir)
