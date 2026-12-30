"""bootstrap_native_dev.sh: shared source trees replace the pinned copies, never duplicate them."""

import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "tools/bootstrap_native_dev.sh"


def run(workspace, **shared):
    environ = {k: v for k, v in os.environ.items() if not k.startswith("RT_CONTROL_SHARED_")}
    environ.update(RT_CONTROL_NATIVE_WS=str(workspace), **{k: str(v) for k, v in shared.items()})
    return subprocess.run(
        ["bash", str(SCRIPT), "paths"], env=environ, capture_output=True, text=True, check=False
    )


def make_workspace(tmp_path):
    for name in ("robot_interfaces", "ros2_control"):
        (tmp_path / "ws/src/vendor" / name).mkdir(parents=True)
    interfaces = tmp_path / "interfaces"
    (interfaces / "robot_rt_control_interfaces").mkdir(parents=True)
    (interfaces / "robot_rt_control_interfaces/package.xml").touch()
    description = tmp_path / "description"
    description.mkdir()
    (description / "package.xml").touch()
    return tmp_path / "ws", interfaces, description


def test_default_paths_are_the_pinned_sources(tmp_path):
    workspace, _, _ = make_workspace(tmp_path)
    result = run(workspace)
    assert result.returncode == 0
    assert result.stdout.splitlines() == [str(ROOT / "src"), str(workspace / "src/vendor")]


def test_shared_trees_replace_pinned_copies(tmp_path):
    workspace, interfaces, description = make_workspace(tmp_path)
    result = run(
        workspace,
        RT_CONTROL_SHARED_INTERFACES=interfaces,
        RT_CONTROL_SHARED_DESCRIPTION=description,
    )
    paths = result.stdout.splitlines()
    assert result.returncode == 0
    assert paths[-2:] == [str(interfaces), str(description)]
    assert str(ROOT / "src/interfaces") in paths and str(ROOT / "src/rt_control") in paths
    assert str(workspace / "src/vendor/ros2_control") in paths
    assert str(workspace / "src/vendor/robot_interfaces") not in paths
    assert str(ROOT / "src/description") not in paths


def test_single_shared_tree_keeps_the_other_pin(tmp_path):
    workspace, interfaces, _ = make_workspace(tmp_path)
    paths = run(workspace, RT_CONTROL_SHARED_INTERFACES=interfaces).stdout.splitlines()
    assert str(ROOT / "src/description") in paths
    assert str(workspace / "src/vendor/robot_interfaces") not in paths


def test_wrong_tree_is_rejected(tmp_path):
    workspace, _, description = make_workspace(tmp_path)
    result = run(workspace, RT_CONTROL_SHARED_INTERFACES=description)
    assert result.returncode != 0
    assert "not a robot_interfaces tree" in result.stderr
