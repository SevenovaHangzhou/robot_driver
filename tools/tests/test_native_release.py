"""Native packaging gate: construct synthetic artifacts; never start ROS or access a bus."""

import hashlib
import json
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import native_release as native
import release_test_runner as runner

HOST = {"rt_cpu": 2, "housekeeping_cpus": [0, 1]}
ENV = {
    "RT_CONTROL_CPUSET": "0-2",
    "RT_CONTROL_START_CPUSET": "0,1",
    "RT_CONTROL_ECAT_STARTUP_CPU": "2",
    "RT_CONTROL_ECAT_STARTUP_PRIORITY": "80",
    "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
}


@pytest.mark.parametrize("domain", ["-1", "08", "233", "test", ""])
def test_invalid_domain_is_rejected(domain):
    with pytest.raises(ValueError, match="ROS_DOMAIN_ID"):
        native.deployment(HOST, ENV | {"ROS_DOMAIN_ID": domain})


def test_domain_and_cpu_binding():
    assert native.deployment(HOST, ENV)["domain"] == 0
    assert native.deployment(HOST, ENV | {"ROS_DOMAIN_ID": "232"})["domain"] == 232
    for key in ENV:
        with pytest.raises(ValueError):
            native.deployment(HOST, {k: v for k, v in ENV.items() if k != key})
    for override in (
        {"RT_CONTROL_CPUSET": "0-1"},
        {"RT_CONTROL_START_CPUSET": "1,2"},
        {"RT_CONTROL_CPUSET": "0-999999999"},
        {"RT_CONTROL_ECAT_STARTUP_CPU": "1"},
    ):
        with pytest.raises(ValueError):
            native.deployment(HOST, ENV | override)


def put(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def test_external_symlinks_and_setuid_rejected(tmp_path):
    root = tmp_path / "install"
    root.mkdir()
    link = root / "linked"
    link.symlink_to(put(tmp_path / "external", "data"))
    with pytest.raises(ValueError, match="link leaves"):
        native.inventory(root)
    link.unlink()
    put(root / "tool", "data").chmod(0o4755)
    with pytest.raises(ValueError, match="unsafe"):
        native.inventory(root)


ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize(
    "variable", ["RT_CONTROL_SHARED_INTERFACES", "RT_CONTROL_SHARED_DESCRIPTION"]
)
def test_release_build_rejects_shared_sources_before_preparation(tmp_path, variable):
    workspace = tmp_path / "ws"
    result = subprocess.run(
        ["bash", str(ROOT / "tools/bootstrap_native_dev.sh"), "release-build", "0" * 40],
        env={
            "PATH": os.environ["PATH"],
            "RT_CONTROL_NATIVE_WS": str(workspace),
            variable: str(tmp_path),
        },
        text=True,
        capture_output=True,
    )
    assert result.returncode != 0 and variable in result.stderr
    assert not workspace.exists()


def test_release_build_rejects_wrong_source_before_creating_output(tmp_path):
    workspace = tmp_path / "ws"
    result = subprocess.run(
        ["bash", str(ROOT / "tools/bootstrap_native_dev.sh"), "release-build", "0" * 40],
        env={"PATH": os.environ["PATH"], "RT_CONTROL_NATIVE_WS": str(workspace)},
        text=True,
        capture_output=True,
    )
    assert result.returncode != 0 and "wrong source SHA" in result.stderr
    assert not workspace.exists()


@pytest.mark.parametrize("shutdown_rc", [0, 1])
def test_native_signal_gate_orders_shutdown_before_child_exit(tmp_path, shutdown_rc):
    # Only the actual bash signal gate runs. PATH contains no real ROS executable.
    (tmp_path / "setsid").symlink_to(shutil.which("setsid"))
    put(
        tmp_path / "ros2",
        f"""#!{sys.executable}
import signal, sys
if sys.argv[1] == 'run':
    assert sys.argv[2:] == ['integ_bringup', 'scope_shutdown', 'fixture']
    print('shutdown', flush=True)
    sys.exit({shutdown_rc})
assert sys.argv[1:4] == ['launch', 'integ_bringup', 'rt_control_scope_runtime.launch.py']
assert 'use_mock_hardware:=true' in sys.argv
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
signal.alarm(8)
print('ready', flush=True)
try:
    signal.pause()
finally:
    print('exit', flush=True)
""",
    ).chmod(0o755)
    wrapper = ROOT / "src/rt_control/integ_bringup/scripts/rt_control_start"
    with subprocess.Popen(
        [
            "/bin/bash",
            str(wrapper),
            "--scope",
            "test",
            "generated_dir:=fixture",
            "use_mock_hardware:=true",
        ],
        env={"PATH": str(tmp_path)},
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    ) as child:
        assert select.select([child.stdout], [], [], 5)[0]
        assert child.stdout.readline().strip() == "ready"
        child.send_signal(signal.SIGTERM)
        output, errors = child.communicate(timeout=10)
        assert output.splitlines() == ["shutdown", "exit"]
        assert ("UNCLEAN_SHUTDOWN" in errors) == bool(shutdown_rc)


@pytest.fixture
def candidate(tmp_path, monkeypatch):
    repo, install, artifact = (tmp_path / name for name in ("repo", "install", "artifact"))
    repo.mkdir()

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=repo, text=True).strip()

    git("init", "-q")
    git("config", "user.name", "fixture")
    git("config", "user.email", "test@example.invalid")
    put(repo / "versions.env", "IGH_VERSION=test\nIGH_COMMIT=" + "b" * 40 + "\n")
    put(repo / "patches/igh/p.patch", "fixture")
    put(repo / "src/interfaces/source-lock.yaml", "contract_version: 1.0.0\ncommit: " + "c" * 40)
    put(
        repo / "deps.repos",
        "repositories:\n  src/vendor/robot_interfaces:\n    version: " + "c" * 40,
    )
    for source, relative in (
        ("description", "robot_description/urdf/model.urdf"),
        ("interfaces", "rt_control_interfaces/msg/State.msg"),
        ("interfaces", "rt_control_interfaces/srv/Request.srv"),
    ):
        put(repo / "src" / source / relative, "fixture")
        put(install / "share" / relative, "fixture")
    git("add", ".")
    tree = git("write-tree", "--prefix=src/description/robot_description/")
    put(
        repo / "src/description/source-lock.yaml",
        yaml.safe_dump({"source_tree": tree, "source_revision": "d" * 40}),
    )
    put(
        repo / "src/rt_control/hwcfg_machines/units/test/deployment.yaml",
        yaml.safe_dump(
            {"robot_variant": "synthetic", "status": "ready", "verified": True, "host": HOST}
        ),
    )
    for name in ("rt_control_start", "scope_shutdown"):
        put(repo / "src/rt_control/integ_bringup/scripts" / name, name).chmod(0o755)
        put(install / "lib/integ_bringup" / name, name).chmod(0o755)
    git("add", ".")
    git("commit", "-qm", "fixture")
    git("update-ref", "refs/remotes/origin/main", "HEAD")
    put(install / "share/integ_bringup/native-source.sha", git("rev-parse", "HEAD"))
    for package in (
        "robot_description",
        "rt_control_interfaces",
        "robot_rt_control_interfaces",
        "robot_system_interfaces",
        "robot_interfaces_qos",
    ):
        put(install / "share" / package / "package.xml", "<package/>")
    selection = {
        "use_mock_hardware": False,
        "robot_variant": "synthetic",
        "machine_unit": "test",
        "physical_profile": "p",
        "control_scope": "s",
    }
    put(
        artifact / "lifecycle.yaml",
        yaml.safe_dump(
            {
                "use_mock_hardware": False,
                "control_scope": "s",
                "host": HOST,
                "staged_hardware_activation": True,
            }
        ),
    )
    put(artifact / "robot_description.xml", "<robot/>")
    put(artifact / "controller_order.yaml", "fixture")
    put(artifact / "controllers.yaml", "fixture")
    put(
        artifact / "artifact.yaml",
        yaml.safe_dump(
            {
                "selection": selection,
                "files": [
                    "lifecycle.yaml",
                    "robot_description.xml",
                    "controllers.yaml",
                    "controller_order.yaml",
                ],
                "kind": "rt_control_composition_artifact",
            }
        ),
    )
    metadata = put(
        tmp_path / "igh.env",
        "IGH_VERSION=test\nIGH_PATCHES=p.patch\nIGH_HRTIMER=1\nIGH_COMMIT=" + "b" * 40,
    )
    monkeypatch.setattr(native, "IGH_METADATA", metadata)
    put(tmp_path / "dpkg-query", '#!/bin/sh\necho "installed ${VERSION:-3.2.0-1}"\n').chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path) + os.pathsep + os.environ["PATH"])
    monkeypatch.delenv("VERSION", raising=False)
    for key, value in ENV.items():
        monkeypatch.setenv(key, value)
    monkeypatch.setenv("ROS_DOMAIN_ID", "12")
    cases = Path(__file__).resolve().parents[2] / "domains/rt_control/testing/cases"
    return [
        "--repo-root",
        str(repo),
        "--cases-dir",
        str(cases),
        "native",
        "--install",
        str(install),
        "--artifact",
        str(artifact),
        "--manifest",
        str(tmp_path / "manifest.json"),
    ]


def test_manifest_and_review_are_bound_to_exact_candidate(candidate, tmp_path):
    assert runner.main(candidate + ["--record"]) == 0
    assert runner.main(candidate + ["--record"]) == 1  # freeze, never replace
    verify = candidate + ["--evidence-dir", str(tmp_path)]
    assert runner.main(verify) == 1
    manifest = tmp_path / "manifest.json"
    data = json.loads(manifest.read_bytes())
    assert data["model"]["source_revision"] == "d" * 40
    assert data["dependencies"]["packages"]["python3-jsonschema"] == "3.2.0-1"
    checks = {}
    for name in native.CHECKS:
        log = put(tmp_path / f"{name}.log", f"fixture {name}")
        checks[name] = {
            "status": "PASS",
            "operator": "fixture",
            "date": "2026-01-01",
            "sha256": native._digest(log),
        }
    put(
        tmp_path / "review.yaml",
        yaml.safe_dump(
            {"manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(), "checks": checks}
        ),
    )
    assert runner.main(verify) == 0
    for name in (
        "rollback.log",
        "mock_shutdown.log",
        "install/lib/integ_bringup/rt_control_start",
        "artifact/controllers.yaml",
        "install/share/robot_description/package.xml",
        "install/share/robot_description/urdf/model.urdf",
        "install/share/rt_control_interfaces/srv/Request.srv",
        "igh.env",
        "manifest.json",
    ):
        path = tmp_path / name
        original = path.read_bytes()
        path.write_bytes(original + b"changed")
        assert runner.main(verify) == 1, name
        path.write_bytes(original)
    shutdown = tmp_path / "mock_shutdown.log"
    shutdown.write_text("UNCLEAN_SHUTDOWN: incomplete\n")
    checks["mock_shutdown"]["sha256"] = native._digest(shutdown)
    put(
        tmp_path / "review.yaml",
        yaml.safe_dump({"manifest_sha256": native._digest(manifest), "checks": checks}),
    )
    assert runner.main(verify) == 1
    shutdown.write_text("fixture mock_shutdown")
    checks["mock_shutdown"]["sha256"] = native._digest(shutdown)
    checks["mock_start"]["status"] = "UNVERIFIED"
    put(
        tmp_path / "review.yaml",
        yaml.safe_dump({"manifest_sha256": native._digest(manifest), "checks": checks}),
    )
    assert runner.main(verify) == 1


@pytest.mark.parametrize("version", ["4.0.0-1", "3.2.1-1"])
def test_unsupported_or_mismatching_installed_schema(candidate, monkeypatch, version):
    monkeypatch.setenv("VERSION", version)
    assert runner.main(candidate + ["--record"]) == 1


def test_foreign_build_or_mock_cannot_be_recorded(candidate, tmp_path):
    path = tmp_path / "artifact/artifact.yaml"
    header = yaml.safe_load(path.read_text())
    header["selection"]["use_mock_hardware"] = True
    path.write_text(yaml.safe_dump(header))
    assert runner.main(candidate + ["--record"]) == 1
    header["selection"]["use_mock_hardware"] = False
    path.write_text(yaml.safe_dump(header))
    put(tmp_path / "install/share/integ_bringup/native-source.sha", "e" * 40)
    assert runner.main(candidate + ["--record"]) == 1
