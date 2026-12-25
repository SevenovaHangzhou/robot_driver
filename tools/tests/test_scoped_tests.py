import sys
import subprocess
import unittest
from pathlib import Path
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import scoped_tests as st

CASES_DIR = ROOT / "domains/rt_control/testing/cases"


class ClassifyTest(unittest.TestCase):
    def test_docs_only_change_needs_repository_gate_only(self):
        plan = st.classify(
            [
                "domains/rt_control/docs/areas/governance/README.md",
                "README.md",
                ".github/CONTRIBUTING.md",
                "src/rt_control/periph_bms/README.md",
            ]
        )
        self.assertFalse(plan["full"])
        self.assertEqual(plan["actions"], ["python3 tools/repository_gate.py"])

    def test_tools_change_runs_quality_gate(self):
        plan = st.classify(["tools/release_test_runner.py"])
        self.assertIn("tools/quality_gate.sh", plan["actions"])

    def test_single_package_change_selects_reverse_dependencies(self):
        plan = st.classify(["src/rt_control/periph_plc_io/src/node.cpp"])
        build, test, report = plan["actions"]
        self.assertIn("--packages-above-and-dependencies periph_plc_io", build)
        self.assertIn("--packages-above periph_plc_io", test)
        self.assertIn("--return-code-on-test-failure", test)
        self.assertNotIn("joint_trajectory_controller", test)
        self.assertEqual(report, "colcon test-result --verbose")
        self.assertFalse(plan["full"])

    def test_private_interface_change_selects_private_package_only(self):
        plan = st.classify(["src/interfaces/rt_control_interfaces/msg/PlcIoState.msg"])
        joined = " ".join(plan["actions"])
        self.assertIn("rt_control_interfaces", joined)
        self.assertNotIn("robot_rt_control_interfaces", joined)
        self.assertNotIn("robot_system_interfaces", joined)

    def test_global_impact_paths_force_full_suite(self):
        for path in (
            "patches/ecat_icube/x.patch",
            "deps.repos",
            "versions.env",
            "docker/rt-control-ci/Dockerfile",
            "tools/native_release.py",
            ".github/workflows/rt-control-ci.yml",
            "tools/bootstrap_native_dev.sh",
            "tools/scoped_tests.py",
            "new_root/config.txt",
            "src/interfaces/source-lock.yaml",
            "src/rt_control/unknown/src/n.cpp",
            "src/rt_control/ctrl_swerve/CMakeLists.txt",
            "src/rt_control/periph_bms/package.xml",
            "src/rt_control/ctrl_rolling_trajectory/src/buffer.cpp",
            "src/rt_control/hwcfg_machines/machines/demo/policies/limits.yaml",
            "src/rt_control/hwcfg_machines/machines/demo/safety_policy.yaml",
        ):
            plan = st.classify([path])
            self.assertTrue(plan["full"], path)
            self.assertIn("joint_trajectory_controller", plan["packages"])

    def test_mixed_changes_deduplicate_actions(self):
        plan = st.classify(
            [
                "src/rt_control/periph_bms/src/bms_node.cpp",
                "src/rt_control/periph_bms/include/bms.hpp",
                "domains/rt_control/PROGRESS.md",
            ]
        )
        colcon = [a for a in plan["actions"] if "colcon" in a]
        self.assertEqual(len(colcon), 3)
        self.assertIn("--packages-above periph_bms", colcon[1])
        self.assertEqual(plan["packages"], ["periph_bms"])

    def test_full_inventory_includes_standalone_packages(self):
        plan = st.classify([], full=True)
        self.assertTrue(
            {"ctrl_gravity_feedforward", "periph_emergency_stop"} <= set(plan["packages"])
        )
        self.assertTrue(set(st.packages_in(ROOT).values()) <= set(plan["packages"]))
        self.assertIn("--packages-up-to", plan["actions"][1])

    def test_additions_cannot_narrow_or_inject(self):
        changed = ["src/rt_control/periph_bms/src/node.cpp"]
        plan = st.classify(changed, extra=["ctrl_swerve"])
        self.assertEqual(plan["packages"], ["ctrl_swerve", "periph_bms"])
        self.assertTrue(st.classify(changed + ["deps.repos"], extra=["ctrl_swerve"])["full"])
        with self.assertRaises(ValueError):
            st.classify(changed, extra=["--packages-skip"])


class AffectedCasesTest(unittest.TestCase):
    def test_plc_change_maps_to_covering_cases(self):
        cases = st.load_case_covers(CASES_DIR)
        affected = st.affected_cases(["src/rt_control/periph_plc_io/src/node.cpp"], cases)
        self.assertIn("TC-FM-03", affected)
        self.assertIn("TC-AR-04", affected)
        self.assertNotIn("TC-RT-01", affected)

    def test_glob_matcher_handles_double_star(self):
        self.assertTrue(
            st.glob_match("src/rt_control/periph_plc_io/**", "src/rt_control/periph_plc_io/a/b.py")
        )
        self.assertFalse(
            st.glob_match("src/rt_control/periph_plc_io/**", "src/rt_control/periph_bms/x.py")
        )
        self.assertTrue(st.glob_match("deps.repos", "deps.repos"))


class CliTest(unittest.TestCase):
    def test_changed_from_git_includes_staged_and_untracked(self):
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d)
            run = lambda *a: subprocess.run(a, cwd=tmp, check=True, capture_output=True)
            run("git", "init", "-q", "-b", "main")
            run("git", "config", "user.email", "t@t")
            run("git", "config", "user.name", "t")
            (tmp / "base.txt").write_text("x")
            run("git", "add", "-A")
            run("git", "commit", "-q", "-m", "base")
            (tmp / "staged.txt").write_text("s")
            run("git", "add", "staged.txt")
            (tmp / "untracked.txt").write_text("u")
            (tmp / "base.txt").write_text("modified")
            changed = st.changed_from_git(tmp, "main")
            self.assertIn("base.txt", changed)
            self.assertIn("staged.txt", changed)
            self.assertIn("untracked.txt", changed)
            self.assertEqual(st.changed_from_git(tmp, "main", committed_only=True), [])
            run("git", "mv", "base.txt", "readme.md")
            self.assertIn("base.txt", st.changed_from_git(tmp, "main"))

    def test_invalid_git_base_is_not_a_clean_tree(self):
        self.assertNotEqual(st.main(["--base", "refs/heads/nonexistent-test-base"]), 0)

    def test_nonzero_build_test_or_report_stops_execution(self):
        for failure in range(3):
            with (
                patch.object(
                    st, "changed_from_git", return_value=["src/rt_control/periph_bms/src/node.cpp"]
                ),
                patch.object(subprocess, "run") as run,
            ):
                run.side_effect = [subprocess.CompletedProcess([], 0)] * failure + [
                    subprocess.CompletedProcess([], 7)
                ]
                self.assertEqual(st.main(["--run"]), 7)
                self.assertEqual(run.call_count, failure + 1)

    def test_plan_mode_exits_zero_regardless_of_repo_state(self):
        rc = st.main(["--repo-root", str(ROOT), "--base", "HEAD"])
        self.assertEqual(rc, 0)


@pytest.mark.parametrize(
    "paths,mode",
    [
        ([".github/CONTRIBUTING.md"], "gate"),
        (["src/rt_control/periph_bms/src/node.cpp"], "scoped"),
        ([".github/CONTRIBUTING.md", "src/interfaces/source-lock.yaml"], "full"),
    ],
)
def test_ci_plan_uses_committed_diff_only(tmp_path, paths, mode):
    output = tmp_path / "github-output"
    with patch.object(st, "changed_from_git", return_value=paths) as diff:
        assert st.main(["--base", "example", "--github-output", str(output)]) == 0
        diff.assert_called_once_with(ROOT, "example", committed_only=True)
    values = dict(line.split("=", 1) for line in output.read_text().splitlines())
    assert values["mode"] == mode
    assert values["packages"].split() == st.classify(paths)["packages"]


if __name__ == "__main__":
    unittest.main()
