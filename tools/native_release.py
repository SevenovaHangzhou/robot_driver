"""D-004: bind a native installation, composition and reviewed evidence. Never launch ROS."""

from __future__ import annotations

from datetime import date
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys

import yaml

IGH_METADATA = Path("/usr/local/share/rt-control/dependency-versions.env")
DEPENDENCIES = (
    "python3-jsonschema",
    "python3-yaml",
    "ros-humble-rclpy",
    "ros-humble-rmw-fastrtps-cpp",
)
CHECKS = ("build", "no_hardware", "mock_start", "mock_shutdown", "cpu_permissions", "rollback")


def _digest(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def inventory(root: Path) -> dict:
    """Hash every file, including executable modes; reject developer overlays and special files."""
    root = root.resolve(strict=True)
    files = {}
    for directory, dirs, names in os.walk(root, onerror=_raise_walk_error):
        for name in sorted(dirs + names):
            path = Path(directory) / name
            rel = path.relative_to(root).as_posix()
            mode = path.lstat().st_mode
            if stat.S_ISLNK(mode):
                if not path.resolve(strict=True).is_relative_to(root):
                    raise ValueError(f"link leaves native installation: {rel}")
                files[rel] = {"link": os.readlink(path)}
            elif stat.S_ISREG(mode):
                if mode & (stat.S_ISUID | stat.S_ISGID | stat.S_IWOTH):
                    raise ValueError(f"unsafe file permissions: {rel}")
                files[rel] = {"sha256": _digest(path), "mode": stat.S_IMODE(mode)}
            elif not stat.S_ISDIR(mode):
                raise ValueError(f"unsupported native file: {rel}")
    if not files:
        raise ValueError(f"empty native tree: {root}")
    return files


def _raise_walk_error(error):
    raise error


def _mapping(path):
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected mapping: {path}")
    return value


def _cpus(text, expected):
    cpus = set()
    for item in text.split(","):
        if not re.fullmatch(r"[0-9]+(?:-[0-9]+)?", item):
            raise ValueError("explicit CPU lists required")
        first, _, last = item.partition("-")
        lo, hi = int(first), int(last or first)
        if hi < lo or hi - lo + 1 > len(expected):
            raise ValueError(f"invalid or unavailable CPU range: {item}")
        cpus.update(range(lo, hi + 1))
    return cpus


def deployment(host, env):
    domain = env.get("ROS_DOMAIN_ID", "0")
    if not re.fullmatch(r"0|[1-9][0-9]{0,2}", domain) or int(domain) > 232:
        raise ValueError("ROS_DOMAIN_ID must be a decimal integer in 0..232")
    if "RT_CONTROL_ROS_DOMAIN_ID" in env and env["RT_CONTROL_ROS_DOMAIN_ID"] != domain:
        raise ValueError("conflicting retired wrapper setting: supply ROS_DOMAIN_ID")
    rt = host["rt_cpu"]
    housekeeping = set(host["housekeeping_cpus"])
    allowed = _cpus(env.get("RT_CONTROL_CPUSET", ""), housekeeping | {rt})
    start = _cpus(env.get("RT_CONTROL_START_CPUSET", ""), housekeeping)
    if (
        env.get("RT_CONTROL_ECAT_STARTUP_CPU") != str(rt)
        or rt not in allowed
        or rt in start
        or start != housekeeping
        or allowed != start | {rt}
    ):
        raise ValueError("CPU sets do not match the selected unit and isolated RT CPU")
    if env.get("RT_CONTROL_ECAT_STARTUP_PRIORITY") != "80":
        raise ValueError("expected explicit approved EtherCAT startup priority (ELECTRI-97)")
    if env.get("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        raise ValueError("expected rmw_fastrtps_cpp")
    return {
        "domain": int(domain),
        "rt_cpu": rt,
        "cpus": sorted(allowed),
        "start": sorted(start),
        "startup_priority": int(env["RT_CONTROL_ECAT_STARTUP_PRIORITY"]),
        "rmw": env["RMW_IMPLEMENTATION"],
    }


def dependencies(repo, identity):
    import jsonschema

    actual = {}
    for package in DEPENDENCIES:
        value = subprocess.check_output(
            ["dpkg-query", "-W", "-f=${db:Status-Status} ${Version}", package], text=True
        )
        status, _, version = value.strip().partition(" ")
        if status != "installed" or not version:
            raise ValueError(f"not installed: {package}")
        actual[package] = version
    schema = jsonschema.__version__
    if (
        not re.fullmatch(r"3\.2\.[0-9]+", schema)
        or actual["python3-jsonschema"].split("-")[0] != schema
    ):
        raise ValueError("loaded and installed jsonschema must agree on 3.2.x")
    metadata = dict(
        line.split("=", 1) for line in IGH_METADATA.read_text().splitlines() if "=" in line
    )
    patches = sorted(p.name for p in (repo / "patches/igh").glob("*.patch"))
    if (
        metadata.get("IGH_COMMIT") != identity["igh_commit"]
        or not patches
        or metadata.get("IGH_VERSION") != identity["igh_version"]
        or metadata.get("IGH_HRTIMER") != "1"
        or metadata.get("IGH_PATCHES", "").split() != patches
    ):
        raise ValueError("installed IgH commit or patch set differs from source")
    return {
        "python": sys.version.split()[0],
        "packages": actual,
        "jsonschema": schema,
        "igh": {
            key: metadata[key]
            for key in ("IGH_COMMIT", "IGH_VERSION", "IGH_HRTIMER", "IGH_PATCHES")
        },
    }


def manifest(repo, identity, install, artifact):
    repo, install, artifact = (p.resolve(strict=True) for p in (repo, install, artifact))
    sha = identity["source_commit"]
    subprocess.run(
        ["git", "-C", str(repo), "merge-base", "--is-ancestor", sha, "origin/main"], check=True
    )
    if (install / "share/integ_bringup/native-source.sha").read_text().strip() != sha:
        raise ValueError("native build does not match selected source SHA")
    for name in ("rt_control_start", "scope_shutdown"):
        path = install / "lib/integ_bringup" / name
        if (
            not os.access(path, os.X_OK)
            or not path.is_file()
            or _digest(path) != _digest(repo / "src/rt_control/integ_bringup/scripts" / name)
        ):
            raise ValueError(f"missing or modified shutdown path: {name}")
    model = _mapping(repo / "src/description/source-lock.yaml")
    tree = subprocess.check_output(
        ["git", "-C", str(repo), "rev-parse", "HEAD:src/description/robot_description"], text=True
    ).strip()
    if model["source_tree"] != tree or not re.fullmatch("[0-9a-f]{40}", model["source_revision"]):
        raise ValueError("model lock mismatch")
    for package in (
        "robot_description",
        "rt_control_interfaces",
        "robot_rt_control_interfaces",
        "robot_system_interfaces",
        "robot_interfaces_qos",
    ):
        if not (install / "share" / package / "package.xml").is_file():
            raise ValueError(f"missing installed package: {package}")
    for package, source, pattern in (
        ("robot_description", "description", "urdf/**/*.urdf"),
        ("rt_control_interfaces", "interfaces", "srv/*.srv"),
        ("rt_control_interfaces", "interfaces", "msg/*.msg"),
    ):
        root = repo / "src" / source / package
        expected = list(root.glob(pattern))
        if not expected:
            raise ValueError(f"missing release inputs: {package}/{pattern}")
        for item in expected:
            installed = install / "share" / package / item.relative_to(root)
            if not installed.is_file() or _digest(item) != _digest(installed):
                raise ValueError(f"installation differs from source: {installed}")
    header = _mapping(artifact / "artifact.yaml")
    selection = header["selection"]
    if not isinstance(selection, dict) or not isinstance(header["files"], list):
        raise ValueError("invalid composition manifest")
    lifecycle = _mapping(artifact / "lifecycle.yaml")
    if (
        header["kind"] != "rt_control_composition_artifact"
        or selection["use_mock_hardware"] is not False
        or lifecycle["use_mock_hardware"] is not False
        or lifecycle["control_scope"] != selection["control_scope"]
        or lifecycle["staged_hardware_activation"] is not True
    ):
        raise ValueError("production requires a matching staged, non-mock artifact")
    if not all(
        isinstance(selection[key], str) and selection[key].strip()
        for key in ("physical_profile", "control_scope", "robot_variant", "machine_unit")
    ):
        raise ValueError("incomplete deployment selection")
    unit = selection["machine_unit"]
    units = repo / "src/rt_control/hwcfg_machines/units"
    if not unit or Path(unit).name != unit or unit in (".", ".."):
        raise ValueError("invalid machine unit")
    config = _mapping(units / unit / "deployment.yaml")
    if (
        config["robot_variant"] != selection["robot_variant"]
        or config["host"] != lifecycle["host"]
        or config.get("status") != "ready"
        or config.get("verified") is not True
    ):
        raise ValueError("artifact does not match the selected deployment")
    artifact_files = inventory(artifact)
    if (
        set(artifact_files) != {"artifact.yaml", *header["files"]}
        or not {
            "controllers.yaml",
            "controller_order.yaml",
            "robot_description.xml",
            "lifecycle.yaml",
        }
        <= artifact_files.keys()
    ):
        raise ValueError("artifact file set mismatch")
    return {
        "schema": "rt-control-native/v1",
        "source": identity,
        "model": model,
        "dependencies": dependencies(repo, identity),
        "deployment": deployment(config["host"], os.environ),
        "selection": selection,
        "unit_files": inventory(units / unit),
        "install": inventory(install),
        "artifact": artifact_files,
    }


def verify_evidence(directory, digest):
    review = _mapping(directory / "review.yaml")
    if review["manifest_sha256"] != digest:
        raise ValueError("evidence does not identify this manifest")
    for check in CHECKS:
        row = review["checks"][check]
        path = directory / f"{check}.log"
        date.fromisoformat(str(row["date"]))
        if (
            row["status"] != "PASS"
            or not isinstance(row["operator"], str)
            or not row["operator"].strip()
            or path.is_symlink()
            or not path.is_file()
            or not path.stat().st_size
            or _digest(path) != row["sha256"]
        ):
            raise ValueError(f"missing, changed or unapproved evidence: {check}")
        if check == "mock_shutdown":
            with path.open("rb") as log:
                if any(b"UNCLEAN_SHUTDOWN" in line for line in log):
                    raise ValueError("unclean Mock shutdown cannot be accepted")


def run(args, identity, findings):
    """A manifest is not a passing verdict. Verification never creates or edits evidence."""
    try:
        if findings:
            raise ValueError("; ".join(findings))
        document = manifest(args.repo_root, identity, args.install, args.artifact)
        encoded = (json.dumps(document, sort_keys=True, indent=2) + "\n").encode()
        digest = hashlib.sha256(encoded).hexdigest()
        if args.record:
            destination = args.manifest.resolve()
            if any(
                destination.is_relative_to(p.resolve())
                for p in (args.install, args.artifact, args.repo_root)
            ):
                raise ValueError("keep the manifest outside the source, install and artifact trees")
            with args.manifest.open("xb") as stream:
                stream.write(encoded)
            print(f"RECORDED (not verified): {digest}")
        else:
            if args.manifest.read_bytes() != encoded:
                raise ValueError("native manifest differs from installed candidate")
            verify_evidence(args.evidence_dir, digest)
            print(f"PASS: native candidate evidence {digest} (not production authorization)")
    except (
        KeyError,
        TypeError,
        ValueError,
        ImportError,
        OSError,
        RuntimeError,
        subprocess.CalledProcessError,
        yaml.YAMLError,
    ) as exc:
        print(f"NATIVE GATE BLOCKED: {exc}", file=sys.stderr)
        return 1
    return 0
