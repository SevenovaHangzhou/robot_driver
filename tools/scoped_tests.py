#!/usr/bin/env python3
"""按影响范围规划本地和 CI 离线验证；发布用例只作提示。"""

from __future__ import annotations

import argparse
import os
import re
import shlex
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PACKAGE_DIRS = ("src/rt_control", "src/description", "src/interfaces")
# Only the pinned upstream roots belong here. Discover all first-party packages, including
# optional plugins that have no reverse dependency in integ_bringup.
UPSTREAM = {
    "robot_rt_control_interfaces",
    "robot_system_interfaces",
    "robot_interfaces_qos",
    "canopen_master_driver",
    "canopen_ros2_control",
    "ethercat_driver",
    "ethercat_generic_cia402_drive",
    "gripper_controllers",
    "joint_trajectory_controller",
}
FULL_PACKAGES = {
    "ctrl_enable_manager",
    "ctrl_rolling_trajectory",
    "hw_semantic_components",
    "periph_emergency_stop",
    "robot_description",
    "ctrl_gravity_feedforward",
}
FULL_FILES = {
    "tools/bootstrap_native_dev.sh",
    "tools/scoped_tests.py",
    "tools/run_scoped_tests.sh",
    "tools/quality_gate.sh",
    "tools/repository_gate.py",
    "tools/rt_control_compose.sh",
    "tools/build_rt_control_image.sh",
    "tools/check_ecat_sync_shutdown_policy.sh",
}


def packages_in(root: Path) -> dict[str, str]:
    packages = {}
    for directory in PACKAGE_DIRS:
        for manifest in (root / directory).glob("*/package.xml"):
            name = manifest.parent.name
            if not re.fullmatch(r"[a-z][a-z0-9_]*", name):
                raise ValueError(f"Invalid package directory: {manifest}")
            packages[manifest.parent.relative_to(root).as_posix()] = name
    return packages


def classify(changed_files: list[str], root: Path = ROOT, *, full=False, extra=()) -> dict:
    packages = packages_in(root)
    selected = set(extra)
    if not selected.issubset(packages.values()):
        raise ValueError(f"Unknown extra packages: {sorted(selected - set(packages.values()))}")
    reasons = []
    quality = False
    for path in changed_files:
        file = Path(path)
        package = packages.get("/".join(file.parts[:3]))
        if file.suffix == ".md":
            reasons.append(f"{path}: 文档")
            continue
        elif path.startswith((".github/workflows/", "patches/", "docker/", "hostsetup/")):
            reason = "构建、部署或上游变更"
        elif (
            path in FULL_FILES
            or file.name in {"package.xml", "CMakeLists.txt"}
            or file.suffix == ".cmake"
        ):
            reason = "构建或选测入口"
        elif path.startswith(("tools/", "domains/rt_control/testing/")):
            quality = True
            reasons.append(f"{path}: 工具与发布目录检查")
            continue
        elif package and len(file.parts) > 3:
            if (
                package in FULL_PACKAGES
                or file.name in {"safety_policy.yaml", "controllers.yaml", "deployment.yaml"}
                or (
                    package == "hwcfg_machines"
                    and {"policies", "controllers", "manifest", "units"}.intersection(file.parts)
                )
                or file.name
                in {"manifest.yaml", "controller_defaults.yaml", "interface_naming.yaml"}
            ):
                reason = "关键控制、模型或部署契约"
            elif (
                "jtc" in file.name.lower()
                or "trajectory" in file.name.lower()
                or file.name == "compose.py"
            ):
                reason = "轨迹控制契约"
            else:
                selected.add(package)
                reasons.append(f"{path}: {package} 及下游")
                continue
        else:
            reason = "全局或未识别路径"
        full = True
        reasons.append(f"{path}: {reason}，全量")

    if full:
        selected = set(packages.values()) | UPSTREAM
    names = sorted(selected)
    actions = []
    if quality or full:
        actions.append(["tools/quality_gate.sh"])
    elif changed_files and not selected:
        actions.append(["python3", "tools/repository_gate.py"])
    if names:
        sources = ["--base-paths", "src"]
        if os.environ.get("RT_CONTROL_NATIVE_WS"):
            sources.append(str(Path(os.environ["RT_CONTROL_NATIVE_WS"]) / "src/vendor"))
        build = "--packages-up-to" if full else "--packages-above-and-dependencies"
        test = "--packages-up-to" if full else "--packages-above"
        actions.extend(
            [
                ["colcon", "build", "--symlink-install", *sources, build, *names],
                [
                    "colcon",
                    "test",
                    "--return-code-on-test-failure",
                    "--event-handlers",
                    "console_direct+",
                    *sources,
                    test,
                    *names,
                ],
                ["colcon", "test-result", "--verbose"],
            ]
        )
    return {
        "full": full,
        "packages": names,
        "reasons": reasons,
        "actions": [shlex.join(a) for a in actions],
    }


def glob_match(pattern: str, path: str) -> bool:
    regex = re.escape(pattern).replace(r"\*\*", ".*").replace(r"\*", "[^/]*")
    return re.fullmatch(regex, path) is not None


def load_case_covers(cases_dir: Path) -> dict[str, list[str]]:
    covers = {}
    for file in sorted(Path(cases_dir).glob("*.yaml")):
        for case in (yaml.safe_load(file.read_text()) or {}).get("cases", []):
            if case.get("status") == "retired":
                continue
            covers[case["id"]] = case.get("covers", [])
    return covers


def affected_cases(changed_files: list[str], covers: dict[str, list[str]]) -> list[str]:
    hits = []
    for case_id, patterns in covers.items():
        if any(glob_match(p, f) for p in patterns for f in changed_files):
            hits.append(case_id)
    return sorted(hits)


def changed_from_git(repo_root: Path, base: str, *, committed_only=False) -> list[str]:
    files = set()
    # Keep both sides of renames, even when the destination is a Markdown file.
    diff = ["diff", "--no-renames", "--name-only", "-z"]
    commands = [[*diff, f"{base}...HEAD", "--"]]
    if not committed_only:
        commands.extend(
            [diff, [*diff, "--cached"], ["ls-files", "-z", "--others", "--exclude-standard"]]
        )
    for args in commands:
        output = subprocess.check_output(["git", *args], cwd=repo_root)
        files.update(os.fsdecode(name) for name in output.split(b"\0") if name)
    return sorted(files)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo-root", type=Path, default=ROOT)
    parser.add_argument("--base", default="origin/main")
    parser.add_argument("--full", action="store_true", help="强制全量")
    parser.add_argument("--add-package", action="append", default=[], help="追加包及下游，可重复")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--run", action="store_true", help="执行动作（默认只打印计划）")
    mode.add_argument("--github-output", type=Path, help="只规划已提交的 PR 差异，输出给 Actions")
    args = parser.parse_args(argv)

    try:
        changed = (
            []
            if args.full
            else changed_from_git(
                args.repo_root, args.base, committed_only=bool(args.github_output)
            )
        )
        plan = classify(changed, args.repo_root, full=args.full, extra=args.add_package)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"无法确定验证范围: {exc}", file=sys.stderr)
        return 2
    if args.github_output:
        scope = "full" if plan["full"] else "scoped" if plan["packages"] else "gate"
        with args.github_output.open("a", encoding="utf-8") as stream:
            print(f"mode={scope}", file=stream)
            print("packages=" + " ".join(plan["packages"]), file=stream)
        print(f"CI: {scope} {' '.join(plan['packages'])}")
        return 0
    if not plan["actions"]:
        print("无改动，无需执行。")
        return 0
    print(f"改动 {len(changed)} 个文件；判定依据：")
    for reason in plan["reasons"][:20]:
        print(f"  - {reason}")
    covers = load_case_covers(args.repo_root / "domains/rt_control/testing/cases")
    hits = affected_cases(changed, covers)
    if hits:
        print(f"受影响的目录用例（信息性）：{', '.join(hits)}")
    print("执行动作：")
    for action in plan["actions"]:
        print(f"  $ {action}")
    if plan["full"]:
        print("注意：命中全局影响路径，本地增量不适用，请跑全量（或交 CI）。")
    if not args.run:
        return 0
    for action in plan["actions"]:
        print(f"==> {action}", flush=True)
        result = subprocess.run(shlex.split(action), cwd=args.repo_root)
        if result.returncode != 0:
            print(f"FAIL: {action}", file=sys.stderr)
            return result.returncode
    print("PASS: scoped tests")
    return 0


if __name__ == "__main__":
    sys.exit(main())
