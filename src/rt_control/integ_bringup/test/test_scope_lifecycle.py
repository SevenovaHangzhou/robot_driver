"""Generic scope lifecycle: order, teardown and bus ownership; no ROS graph or bus."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from launch import LaunchContext

from integ_bringup import scope_lifecycle as lifecycle

BRINGUP = Path(__file__).resolve().parents[1]
PLAN = {
    "hardware_activation_order": ["canopen_encoders", "ecat_master"],
    "motion_controllers": ["swerve_controller"],
    "lifecycle_controllers": ["joint_state_broadcaster", "enable_manager"],
}


class Backend:
    def __init__(self, fail=()):
        self.calls, self.fail = [], set(fail)

    def hardware_state(self, name, state):
        self.calls.append(("hardware", name, state))
        return ("hardware", name, state) not in self.fail

    def quiesce(self, names):
        self.calls.append(("quiesce", tuple(names)))
        return ("quiesce", tuple(names)) not in self.fail

    def disable(self):
        self.calls.append(("disable",))
        return ("disable",) not in self.fail


def test_state_sources_activate_first_and_failure_stops_before_actuators():
    backend = Backend(fail={("hardware", "canopen_encoders", lifecycle.ACTIVE)})
    with pytest.raises(RuntimeError, match="canopen_encoders"):
        lifecycle.activate_hardware(backend, PLAN)
    assert backend.calls == [("hardware", "canopen_encoders", lifecycle.ACTIVE)]


def test_shutdown_disables_before_lifecycle_and_cleans_hardware_in_reverse():
    backend = Backend()
    assert lifecycle.shutdown_sequence(backend, PLAN, log=lambda _: None)
    assert backend.calls == [
        ("quiesce", ("swerve_controller",)),
        ("disable",),
        ("quiesce", ("joint_state_broadcaster", "enable_manager")),
        ("hardware", "ecat_master", lifecycle.INACTIVE),
        ("hardware", "ecat_master", lifecycle.UNCONFIGURED),
        ("hardware", "canopen_encoders", lifecycle.INACTIVE),
        ("hardware", "canopen_encoders", lifecycle.UNCONFIGURED),
    ]


def test_optional_recorder_stops_after_the_drives_are_disabled():
    backend = Backend()
    plan = {**PLAN, "recorder_controllers": ["runtime_log_recorder"]}
    assert lifecycle.shutdown_sequence(backend, plan, log=lambda _: None)
    assert backend.calls[:3] == [
        ("quiesce", ("swerve_controller",)),
        ("disable",),
        ("quiesce", ("joint_state_broadcaster", "enable_manager", "runtime_log_recorder")),
    ]


def test_failed_disable_is_reported_and_claimed_hardware_is_not_deactivated():
    backend = Backend(
        fail={("disable",), ("quiesce", ("joint_state_broadcaster", "enable_manager"))}
    )
    assert not lifecycle.shutdown_sequence(backend, PLAN, log=lambda _: None)
    assert not [call for call in backend.calls if call[0] == "hardware"]


def test_bus_lock_is_exclusive_until_released(tmp_path):
    held = lifecycle.acquire_bus_locks(["ethercat-master-0", "can-can0"], tmp_path)
    with pytest.raises(RuntimeError, match="ethercat-master-0"):
        lifecycle.acquire_bus_locks(["ethercat-master-0"], tmp_path)
    for stream in held:
        stream.close()
    again = lifecycle.acquire_bus_locks(["ethercat-master-0"], tmp_path)
    for stream in again:
        stream.close()


def test_scope_launch_writes_the_failed_self_check_and_does_not_start(monkeypatch, tmp_path):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_launch_self_check", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module,
        "load_artifact",
        lambda directory, **_: SimpleNamespace(
            staged_hardware_activation=True,
            lifecycle={"bus_locks": []},
            controller_order={"inactive": [], "active": []},
            robot_description="<robot name='synthetic'/>",
            runtime_dir=Path(directory),
            runtime_parameters={},
        ),
    )
    entry = {"source": "ethercat/master0", "blocking": True, "detail": "not attached"}

    def preflight(_):
        raise module.SelfCheckFailed([entry])

    monkeypatch.setattr(module, "preflight", preflight)
    monkeypatch.setattr(module, "acquire_bus_locks", lambda names: [])
    monkeypatch.setattr(module, "Node", lambda **_: pytest.fail("Node after a failed self-check"))
    monkeypatch.setenv("RT_CONTROL_STATE_DIR", str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="false",
        control_scope="arms_only",
        physical_profile="",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-01",
        generated_dir="/synthetic/artifact",
    )
    with pytest.raises(RuntimeError, match="not attached"):
        module.setup(context)
    report = json.loads((tmp_path / "self_check/arms_only.json").read_text())
    assert not report["passed"] and report["entries"] == [entry]


def test_scope_launch_preserves_speed_in_regeneration_before_preflight(monkeypatch, tmp_path):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_speed", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "acquire_bus_locks", lambda _: pytest.fail("unexpected bus lock"))
    monkeypatch.setattr(module, "preflight", lambda _: pytest.fail("unexpected preflight"))
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="false",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-Advantech-01",
        physical_profile="advantech_full",
        control_scope="advantech_full_trajectory",
        generated_dir=str(tmp_path),
        speed_profile="2",
    )
    # A missing artifact must request the same gear when regenerated, before any hardware work.
    with pytest.raises(ValueError, match="--speed-profile 2"):
        module.setup(context)


def test_scope_launch_reads_artifact_locks_then_preflights_before_any_node(monkeypatch):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.generate_launch_description()
    assert not hasattr(module, "compose"), "Launch must not compose or write configuration"
    calls = []

    def load_artifact(directory, **selection):
        calls.append(("artifact", directory, selection["control_scope"]))
        return SimpleNamespace(
            staged_hardware_activation=True,
            lifecycle={"bus_locks": ["ethercat-master-0"]},
            controller_order={"inactive": [], "active": []},
            robot_description="<robot name='synthetic'/>",
            runtime_dir=Path(directory),
            runtime_parameters={},
        )

    monkeypatch.setattr(module, "load_artifact", load_artifact)
    monkeypatch.setattr(
        module, "acquire_bus_locks", lambda names: calls.append(("lock", tuple(names))) or []
    )

    def preflight(_):
        calls.append(("preflight",))
        raise RuntimeError("synthetic preflight rejection")

    monkeypatch.setattr(module, "preflight", preflight)
    monkeypatch.setattr(module, "Node", lambda **_: pytest.fail("Node before preflight"))
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="false",
        control_scope="chassis_only",
        physical_profile="",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-01",
        generated_dir="/synthetic/artifact",
    )
    with pytest.raises(RuntimeError, match="synthetic preflight"):
        module.setup(context)
    assert calls == [
        ("artifact", "/synthetic/artifact", "chassis_only"),
        ("lock", ("ethercat-master-0",)),
        ("preflight",),
    ]


@pytest.mark.parametrize(
    "inactive, expected",
    [([], ["lifecycle"]), (["swerve_controller"], ["motion", "lifecycle"])],
)
def test_scope_launch_spawns_motion_only_when_the_scope_declares_it(
    monkeypatch, tmp_path, inactive, expected
):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module,
        "load_artifact",
        lambda directory, **_: SimpleNamespace(
            staged_hardware_activation=True,
            lifecycle={"bus_locks": []},
            controller_order={"inactive": inactive, "active": ["enable_manager"]},
            robot_description="<robot name='synthetic'/>",
            runtime_dir=Path(directory),
            runtime_parameters={},
        ),
    )
    monkeypatch.setattr(module, "preflight", lambda _: [])
    monkeypatch.setenv("RT_CONTROL_STATE_DIR", str(tmp_path))
    spawners = []
    real_node = module.Node

    def node(**kwargs):
        if kwargs["executable"] == "spawner":
            spawners.append("motion" if "--inactive" in kwargs["arguments"] else "lifecycle")
            assert kwargs["arguments"][0] in [*inactive, "enable_manager"]
        return real_node(**kwargs)

    monkeypatch.setattr(module, "Node", node)
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="true",
        control_scope="synthetic",
        physical_profile="",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-01",
        generated_dir="/synthetic/artifact",
    )
    module.setup(context)
    assert sorted(spawners) == sorted(expected)


@pytest.mark.parametrize(
    "declared,override,expected",
    [(False, "", False), (True, "", True), (True, "false", False), (False, "true", True)],
)
def test_scope_launch_runs_robot_state_publisher_as_the_scope_declares(
    monkeypatch, tmp_path, declared, override, expected
):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module,
        "load_artifact",
        lambda directory, **_: SimpleNamespace(
            staged_hardware_activation=True,
            lifecycle={"bus_locks": [], "publish_robot_state": declared},
            controller_order={"inactive": [], "active": ["enable_manager"]},
            robot_description="<robot name='synthetic'/>",
            runtime_dir=Path(directory),
            runtime_parameters={},
        ),
    )
    monkeypatch.setattr(module, "preflight", lambda _: [])
    monkeypatch.setenv("RT_CONTROL_STATE_DIR", str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="true",
        control_scope="synthetic",
        physical_profile="",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-01",
        generated_dir="/synthetic/artifact",
        publish_robot_state=override,
    )
    actions = module.setup(context)
    executables = [getattr(action, "node_executable", None) for action in actions]
    assert ("robot_state_publisher" in executables) == expected


def test_scope_launch_starts_the_unit_peripherals_from_the_artifact(monkeypatch, tmp_path):
    path = BRINGUP / "launch/rt_control_scope_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("scope_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    peripheral = {
        "name": "lpms_nav3",
        "package": "periph_imu_lpms",
        "executable": "lpms_nav3_can_node",
        "config_file": "peripherals/lpms_nav3.yaml",
    }
    monkeypatch.setattr(
        module,
        "load_artifact",
        lambda directory, **_: SimpleNamespace(
            staged_hardware_activation=True,
            lifecycle={"bus_locks": [], "optional_peripherals": [peripheral]},
            controller_order={"inactive": [], "active": ["enable_manager"]},
            robot_description="<robot name='synthetic'/>",
            runtime_dir=Path(directory),
            runtime_parameters={},
        ),
    )
    monkeypatch.setattr(module, "preflight", lambda _: [])
    monkeypatch.setenv("RT_CONTROL_STATE_DIR", str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(
        use_mock_hardware="false",
        control_scope="chassis_only",
        physical_profile="",
        robot_variant="Alfa_V3",
        machine_unit="Alfa_V3-Advantech-01",
        generated_dir="/synthetic/artifact",
        publish_robot_state="",
    )
    actions = module.setup(context)
    nodes = [action for action in actions if getattr(action, "node_executable", None)]
    imu = [node for node in nodes if node.node_executable == "lpms_nav3_can_node"]
    assert len(imu) == 1 and imu[0].node_package == "periph_imu_lpms"


def test_capability_document_is_derived_from_the_lifecycle_plan():
    document = lifecycle.capability_document(
        {
            "control_scope": "chassis_only",
            "use_mock_hardware": False,
            "capabilities": [{"name": "chassis_velocity", "topic": "/rt/base/cmd_vel"}],
            "hardware": [{"name": "ecat", "plugin": "ethercat_driver/EthercatDriver"}],
        }
    )
    assert document["schema_version"] == 1
    assert document["control_scope"] == "chassis_only"
    assert document["capabilities"][0]["topic"] == "/rt/base/cmd_vel"


def test_realtime_qualification_is_skipped_for_mock_and_rejects_shared_rt_cpu(tmp_path):
    plan = {"use_mock_hardware": True, "host": {"rt_cpu": 7, "housekeeping_cpus": [7]}}
    assert lifecycle.qualify_realtime(tmp_path, plan, activated=True) is None
    plan["use_mock_hardware"] = False
    with pytest.raises(RuntimeError, match="housekeeping"):
        lifecycle.qualify_realtime(tmp_path, plan, activated=True)
