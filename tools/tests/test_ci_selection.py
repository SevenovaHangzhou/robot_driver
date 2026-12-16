"""Exercise the workflow's commands without installing packages or launching ROS."""

import os
from pathlib import Path
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = ROOT / ".github/workflows/rt-control-ci.yml"


def run_step(name, folder, **variables):
    jobs = yaml.load(WORKFLOW.read_text(), Loader=yaml.BaseLoader)["jobs"]
    command = next(s["run"] for s in jobs["build"]["steps"] if s.get("name") == name)
    # Stub the tool boundary, not the branch conditions or argument construction.
    stubs = """
source() { :; }
rosdep() { :; }
ccache() { :; }
colcon() {
  if [[ $1 == list ]]; then echo src/rt_control/periph_bms; fi
  echo "$@" >> "$TRACE"
  if [[ $1 == test ]]; then return "${TEST_RESULT:-0}"; fi
}
"""
    return subprocess.run(
        ["bash", "-eo", "pipefail", "-c", stubs + command],
        cwd=ROOT,
        env=dict(
            os.environ,
            GITHUB_OUTPUT=str(folder / "output"),
            GITHUB_ENV=str(folder / "env"),
            TRACE=str(folder / "trace"),
            RT_CONTROL_NATIVE_WS=str(folder),
            **variables,
        ),
        check=True,
    )


def variables(path):
    return dict(line.split("=", 1) for line in path.read_text().splitlines())


@pytest.mark.parametrize(
    "mode,force_full", [("scoped", False), ("full", False), ("gate", True), ("", True)]
)
def test_ci_build_and_test_targets(tmp_path, mode, force_full):
    run_step(
        "Resolve build and test selection",
        tmp_path,
        MODE=mode,
        PACKAGES="periph_bms" if mode == "scoped" else "",
        FORCE_FULL=str(force_full).lower(),
    )
    plan = variables(tmp_path / "output")
    env = {"MODE": plan["mode"], "PACKAGES": plan["packages"]}
    run_step("Install package dependencies", tmp_path, **env)
    run_step("Build", tmp_path, **env, **variables(tmp_path / "env"))
    run_step("Test", tmp_path, **env)
    commands = [line.split() for line in (tmp_path / "trace").read_text().splitlines()]
    listing, build, *tests, report = commands
    assert (listing[0], build[0], report[0]) == ("list", "build", "test-result")
    assert all(t[0] == "test" and "--return-code-on-test-failure" in t for t in tests)
    if mode == "scoped":
        assert all("--packages-above-and-dependencies" in c for c in (listing, build))
        assert len(tests) == 1 and tests[0][-2:] == ["--packages-above", "periph_bms"]
        assert all("joint_trajectory_controller" not in cmd for cmd in commands)
    else:
        for cmd in (listing, build, tests[0]):
            assert {"--packages-up-to", "ctrl_gravity_feedforward", "periph_emergency_stop"} <= set(
                cmd
            )
        assert "joint_trajectory_controller" in tests[0][tests[0].index("--packages-skip") + 1 :]
        assert tests[-1][-2:] == ["--packages-select", "joint_trajectory_controller"]
        assert "sequential" in tests[-1]


def test_scoped_failure_is_not_masked_by_successful_reporting(tmp_path):
    with pytest.raises(subprocess.CalledProcessError) as exc:
        run_step("Test", tmp_path, MODE="scoped", PACKAGES="periph_bms", TEST_RESULT="7")
    assert exc.value.returncode == 7
