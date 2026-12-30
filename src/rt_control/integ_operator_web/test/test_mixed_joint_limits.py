"""Mixed radian/metre trajectories must respect explicitly configured linear limits."""

from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from spline_checks import check_points
from test_arm_console import setup  # noqa: F401
from integ_operator_web.arm.console_types import ConsoleError, config_from_mapping
from integ_operator_web.arm.trajectory import Limits, plan_move, plan_stop


def test_linear_axis_and_stop_keep_metre_limits(setup):
    console, _, _ = setup
    joints = list(console.model.joints)
    joints[1] = replace(joints[1], kind="prismatic", velocity=0.1666)
    console.model = SimpleNamespace(joints=joints)
    gear = replace(console.config.gears[0], prismatic_limits=Limits(0.03, 0.06, 0.24))
    bounds = console._limits(gear, (0.0, 0.0), (0.6, 0.3))
    plan = plan_move((0.0, 0.0), (0.6, 0.3), bounds)
    for trajectory in (plan, plan_stop(plan, plan.duration * 0.3, bounds)):
        for i in range(501):
            state = trajectory.state(trajectory.duration * i / 500)
            assert abs(state.velocities[1]) <= 0.03 + 1e-10
            assert abs(state.accelerations[1]) <= 0.06 + 1e-10
        assert (
            max(abs(jerk * trajectory.direction[1]) for _, jerk in trajectory.profile.segments)
            <= 0.24 + 1e-10
        )


def test_moving_linear_axis_requires_units_but_stationary_does_not(setup):
    console, _, _ = setup
    joints = list(console.model.joints)
    joints[1] = replace(joints[1], kind="prismatic")
    console.model = SimpleNamespace(joints=joints)
    gear = console.config.gears[0]
    console._limits(gear, (0.0, 0.0), (0.2, 0.0))
    with pytest.raises(ConsoleError, match="米制"):
        console._limits(gear, (0.0, 0.0), (0.2, 0.1))


@pytest.fixture
def mixed(setup):
    console, driver, clock = setup
    path = Path(__file__).resolve().parents[1] / "config/arm.yaml"
    console.config = config_from_mapping(yaml.safe_load(path.read_text()))
    arm, lift = console.model.joints
    lift = replace(lift, kind="prismatic", lower=-1.033, upper=0.017, velocity=0.1666)
    console.model = replace(console.model, joints=(arm, lift))
    console.update(positions={arm.name: 0.0, lift.name: -0.2})
    return console, driver, clock


def test_shipped_gears_enable_lift_and_default_to_leisure(mixed):
    console, driver, _ = mixed
    info = console.static_info()
    assert info["prismatic_hold_m"] == pytest.approx(0.0001)
    assert [g["name"] for g in info["gears"]] == ["leisure", "sport"]
    for g, expected in zip(info["gears"], [(10, 20, 80), (30, 60, 240)]):
        assert g["prismatic_motion"]
        assert console.config.gear(g["name"]).prismatic_limits == Limits(0.1666, 0.4, 0.8)
        assert (g["velocity_deg_s"], g["acceleration_deg_s2"], g["jerk_deg_s3"]) == pytest.approx(
            expected
        )
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", console.robot.positions, "test_low5")
    assert error.value.code == "bad_gear" and not driver.sent


@pytest.mark.parametrize("gear", ["leisure", "sport"])
@pytest.mark.parametrize("goal", [-0.2001, -0.20001, -0.2, -0.1999])
def test_lift_stays_at_measured_position_for_entire_move_and_stop(mixed, gear, goal):
    console, driver, clock = mixed
    target = {"left_joint1": 0.8, "left_joint2": goal}
    review = console.preview(target, gear)
    assert review["max_delta_mm"] == 0.0
    assert review["held_joints"] == {"left_joint2": -0.2}
    assert target["left_joint2"] == goal
    console.execute("s1", target, gear, target_review_id=review["target_review_id"])
    points = driver.sent[0][1]
    assert points[-1].positions[0] == pytest.approx(0.8)
    assert max(abs(p.velocities[0]) for p in points) == pytest.approx(
        math.radians(10 if gear == "leisure" else 30)
    )
    clock.now += 0.5
    console.update(feedback_at=clock())
    assert console.stop()["stopping"]
    assert len(driver.sent) == 2
    for _, trajectory, _ in driver.sent:
        for p in trajectory:
            assert p.positions[1] == -0.2
            assert p.velocities[1] == p.accelerations[1] == 0.0


@pytest.mark.parametrize("gear", ["leisure", "sport"])
@pytest.mark.parametrize("goal", [-0.200100001, -0.199899999, -0.201])
def test_custom_gear_without_linear_limits_still_rejects_entire_request(mixed, gear, goal):
    console, driver, _ = mixed
    console.config = replace(
        console.config, gears=(replace(console.config.gear(gear), prismatic_limits=None),)
    )
    assert not console.static_info()["gears"][0]["prismatic_motion"]
    target = {"left_joint1": 0.2, "left_joint2": goal}
    for command in (console.preview, lambda t, g: console.execute("s1", t, g)):
        with pytest.raises(ConsoleError, match="0.1 mm") as error:
            command(target, gear)
        assert error.value.code == "missing_prismatic_limits"
    assert not driver.sent


def test_hold_only_is_not_a_move_and_rotation_has_no_linear_deadband(mixed):
    console, driver, _ = mixed
    target = {"left_joint1": 0.0, "left_joint2": -0.2001}
    assert console.preview(target, "leisure")["duration_s"] == 0.0
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target, "leisure")
    assert error.value.code == "no_motion" and not driver.sent
    target["left_joint1"] = 0.00005
    console.execute("s1", target, "leisure")
    assert driver.sent[0][1][-1].positions[0] == pytest.approx(0.00005)


def test_send_uses_fresh_hold_but_review_binds_requested_values(mixed):
    console, driver, _ = mixed
    target = {"left_joint1": 0.2, "left_joint2": -0.20005}
    preview = console.preview(target, "leisure")
    review = preview["target_review_id"]
    assert preview["held_joints"] == {"left_joint2": -0.2}
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target | {"left_joint2": -0.2}, "leisure", target_review_id=review)
    assert error.value.code == "target_changed" and not driver.sent
    console.update(positions={"left_joint1": 0.0, "left_joint2": -0.20009})
    console.execute("s1", target, "leisure", target_review_id=review)
    assert all(point.positions[1] == -0.20009 for point in driver.sent[0][1])


def test_review_is_void_once_a_held_lift_would_have_to_move(mixed):
    console, driver, _ = mixed
    target = {"left_joint1": 0.2, "left_joint2": -0.2}
    review = console.preview(target, "leisure")["target_review_id"]
    console.update(positions={"left_joint1": 0.0, "left_joint2": -0.2002})
    with pytest.raises(ConsoleError) as error:
        console.execute(
            "s1",
            target,
            "leisure",
            prismatic_moves=("left_joint2",),
            target_review_id=review,
        )
    assert error.value.code == "target_changed" and not driver.sent


def test_feedback_drift_during_mode_switch_cannot_move_lift(mixed):
    from test_arm_modes import arm_rig

    console, driver, _, feedback = arm_rig(mixed)
    target = {"left_joint1": 0.2, "left_joint2": -0.2}
    review = console.preview(target, "leisure")["target_review_id"]

    def switch(mode):
        feedback.switch(mode)
        console.update(positions={"left_joint1": 0.0, "left_joint2": -0.2002})

    console.modes.switch = switch
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target, "leisure", target_review_id=review)
    assert error.value.code == "target_changed"
    assert feedback.calls == ["jtc"] and not driver.sent


@pytest.mark.parametrize("reading", [math.nan, math.inf, -math.inf])
def test_invalid_feedback_does_not_count_as_holding(mixed, reading):
    console, driver, _ = mixed
    console.update(positions={"left_joint1": 0.0, "left_joint2": reading})
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", {"left_joint1": 0.2, "left_joint2": -0.2}, "leisure")
    assert error.value.code == "feedback_invalid" and not driver.sent


@pytest.mark.parametrize("measured, goal", [(0.017, 0.01701), (0.01701, 0.017)])
def test_hold_never_bypasses_position_limits(mixed, measured, goal):
    console, driver, _ = mixed
    console.update(positions={"left_joint1": 0.0, "left_joint2": measured})
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", {"left_joint1": 0.1, "left_joint2": goal}, "leisure")
    assert error.value.code == "target_out_of_range" and not driver.sent


@pytest.mark.parametrize("gear", ["leisure", "sport"])
@pytest.mark.parametrize("arm, lift", [(0.0, -1.033), (0.0, 0.017), (0.02, -0.8), (0.7, -0.4)])
def test_active_lift_and_stop_obey_per_axis_limits(mixed, gear, arm, lift):
    console, driver, clock = mixed
    target = {"left_joint1": arm, "left_joint2": lift}
    review = console.preview(target, gear)
    assert review["held_joints"] == {}
    assert review["max_delta_mm"] == pytest.approx(abs(lift + 0.2) * 1000)
    result = console.execute("s1", target, gear, prismatic_moves=["left_joint2"])
    assert result["duration_s"] == review["duration_s"]
    points = driver.sent[0][1]
    assert points[0].positions == (0.0, -0.2)
    assert points[-1].positions == (arm, lift)
    linear = Limits(0.1666, 0.4, 0.8)
    if not arm:
        path_limits = console._limits(console.config.gear(gear), (0.0, -0.2), (arm, lift))
        assert path_limits.acceleration == linear.acceleration
        assert path_limits.jerk == linear.jerk
        assert max(abs(p.velocities[1]) for p in points) == pytest.approx(linear.velocity)
    clock.now += review["duration_s"] * 0.35
    console.update(feedback_at=clock())
    assert console.stop()["stopping"]
    assert len(driver.sent) == 2
    for _, trajectory, _ in driver.sent:
        check_points(trajectory, linear, axes=[1], bounds=console.bounds())
        check_points(trajectory, console.config.gear(gear).limits, axes=[0])
        assert trajectory[-1].velocities == trajectory[-1].accelerations == (0.0, 0.0)
        # The running JTC compares segment averages strictly, with integer-ns timestamps.
        for a, b in zip(trajectory, trajectory[1:]):
            dt = (round(b.time * 1e9) - round(a.time * 1e9)) * 1e-9
            assert abs(b.positions[1] - a.positions[1]) / dt <= linear.velocity
        assert min(-0.2, lift) <= trajectory[-1].positions[1] <= max(-0.2, lift)


@pytest.mark.parametrize("goal", [-0.200100001, -0.199899999])
def test_explicit_lift_just_outside_hold_requires_same_intent_at_send(mixed, goal):
    console, driver, _ = mixed
    target = {"left_joint1": 0.0, "left_joint2": goal}
    request = {"prismatic_moves": ["left_joint2"]}
    assert console.preview(target, "sport")["held_joints"] == {}
    console.update(positions=target)
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target, "sport", **request)
    assert error.value.code == "target_changed" and not driver.sent
    console.update(positions=target | {"left_joint2": -0.2})
    console.execute("s1", target, "sport", **request)
    assert driver.sent[0][1][-1].positions == (0.0, goal)


@pytest.mark.parametrize(
    "measured, code", [(0.01701, "target_out_of_range"), (-0.2, "feedback_stale")]
)
def test_active_lift_needs_valid_fresh_start(mixed, measured, code):
    console, driver, clock = mixed
    console.update(positions={"left_joint1": 0.0, "left_joint2": measured})
    if code == "feedback_stale":
        clock.now += console.config.max_feedback_age + 0.01
    target = {"left_joint1": 0.1, "left_joint2": -0.4}
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target, "sport", prismatic_moves=["left_joint2"])
    assert error.value.code == code and not driver.sent


@pytest.mark.parametrize("start, end", [(-1.033, 0.017), (0.017, -1.033)])
def test_late_stop_preserves_exact_lift_endpoint(mixed, start, end):
    console, driver, clock = mixed
    console.update(positions={"left_joint1": 0.0, "left_joint2": start})
    target = {"left_joint1": 0.0, "left_joint2": end}
    result = console.execute("s1", target, "leisure", prismatic_moves=["left_joint2"])
    clock.now += console.config.start_delay + 0.99 * result["duration_s"]
    console.update(feedback_at=clock())
    assert console.stop()["stopping"] and len(driver.sent) == 2
    for _, points, _ in driver.sent:
        assert all(-1.033 <= p.positions[1] <= 0.017 for p in points)
        assert points[-1].positions[1] == end


@pytest.mark.parametrize("declared", [(), ["left_joint1"], None, "left_joint2"])
def test_only_explicit_linear_edits_can_move_lift(mixed, declared):
    console, driver, _ = mixed
    target = {"left_joint1": 0.3, "left_joint2": -0.20011}
    with pytest.raises(ConsoleError) as error:
        console.execute("s1", target, "leisure", prismatic_moves=declared)
    assert error.value.code == "target_changed" and not driver.sent


def test_lift_obeys_slower_model_and_rejects_out_of_range(mixed):
    console, driver, _ = mixed
    arm, lift = console.model.joints
    console.model = replace(console.model, joints=(arm, replace(lift, velocity=0.05)))
    target = {"left_joint1": 0.0, "left_joint2": -0.8}
    with pytest.raises(ConsoleError) as error:
        console.execute(
            "s1", target | {"left_joint2": -1.034}, "sport", prismatic_moves=[lift.name]
        )
    assert error.value.code == "target_out_of_range" and not driver.sent
    console.execute("s1", target, "sport", prismatic_moves=[lift.name])
    assert max(abs(p.velocities[1]) for p in driver.sent[0][1]) <= 0.05
