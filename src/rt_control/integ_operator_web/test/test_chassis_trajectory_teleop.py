"""Protocol of manual driving on a trajectory-mode chassis, with a scripted chassis and planner."""

from concurrent.futures import Future
from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from integ_operator_web import chassis_teleop as ct  # noqa: E402

FORWARD, NEUTRAL = (0.3, 0.0, 0.0), (0.0, 0.0, 0.0)
S = 1_000_000_000


class Now:
    """Executor that runs the job immediately."""

    def submit(self, work):
        future = Future()
        future.set_result(work())
        return future


class FakePlanner:
    status = ct.READY

    def __init__(self, configuration):
        self.commits, self.calls = 0, []

    def start(self, angles, target):
        self.calls.append(("start", target))
        return self.status, "geometry"

    def handoff(self, at_s):
        return at_s

    def resume(self, at_s, target, allow_change):
        self.calls.append(("resume", round(at_s, 3), target, allow_change))
        return self.status, "geometry"

    def commit(self):
        self.commits += 1


class Chassis:
    def __init__(self):
        self.now = 100.0
        self.sent, self.receives, self.planner = [], True, None
        self.state = SimpleNamespace(
            activation_session=SimpleNamespace(uuid=bytes(range(16))),
            epoch=1,
            command_ready=True,
            configuration_valid=True,
            configuration_id=1,
            limits_version=9,
            phase=ct.HOLDING,
            timeline_revision=0,
            last_consumed_sequence=0,
            last_command_session=SimpleNamespace(uuid=bytes(16)),
            last_command_epoch=0,
            last_sequence=0,
            last_result=0,
            reason=0,
            stop_reason=0,
            reference_valid=True,
            body_twist=[0.0] * 3,
            steering_angle=[0.0] * 4,
            measured_stopped=True,
        )
        self.teleop = ct.TrajectoryTeleop(self.send, planner=self.plan, executor=Now())
        self.teleop.on_configuration(
            SimpleNamespace(
                activation_session=self.state.activation_session,
                configuration_id=1,
                limits_version=9,
                configuration=SimpleNamespace(minimum_lead_s=0.2),
            )
        )
        self.report()

    def plan(self, configuration):
        self.planner = FakePlanner(configuration)
        return self.planner

    def send(self, command):
        if not self.receives:
            return False
        self.sent.append(command)
        return True

    def report(self, **changes):
        vars(self.state).update(changes)
        self.teleop.on_state(SimpleNamespace(**vars(self.state)), self.now)

    def tick(self, target, count=1, report=True):
        for _ in range(count):
            self.now += 0.02
            if report:
                self.report()
            self.teleop.tick(target, self.now, round(self.now * S))

    def receipt(self, result, reason=0):
        command = self.sent[-1]
        self.report(
            last_command_session=SimpleNamespace(uuid=command.session),
            last_command_epoch=command.epoch,
            last_sequence=command.sequence,
            last_consumed_sequence=command.sequence,
            last_result=result,
            reason=reason,
        )

    def install(self):
        sequence = self.sent[-1].sequence
        self.report(timeline_revision=sequence, last_consumed_sequence=sequence)

    def stopped_by_chassis(self, reason, phase=ct.HOLDING):
        self.report(
            epoch=self.state.epoch + 1,
            timeline_revision=0,
            last_consumed_sequence=0,
            phase=phase,
            stop_reason=reason,
        )


def driving():
    chassis = Chassis()
    chassis.tick(FORWARD, 2)
    chassis.install()
    chassis.report(phase=ct.TRACK)
    return chassis


def test_first_push_sends_one_plan_with_enough_lead():
    chassis = Chassis()
    chassis.tick(FORWARD, 5)
    assert len(chassis.sent) == 1  # no second plan before the installation receipt
    first = chassis.sent[0]
    assert (first.epoch, first.sequence, first.base_revision, first.limits_version) == (1, 1, 0, 9)
    assert first.replace_from_ns - round(100.04 * S) > 0.3 * S


def test_held_stick_renews_the_installed_plan():
    chassis = driving()
    first = chassis.sent[0]
    chassis.tick(FORWARD, 12)
    second = chassis.sent[1]
    assert (second.sequence, second.base_revision) == (2, 1)
    call = chassis.planner.calls[-1]
    assert call[0] == "resume" and call[3] is True
    assert abs(call[1] - (second.replace_from_ns - first.replace_from_ns) / S) < 1e-3
    assert chassis.planner.commits == 1


def test_waiting_for_the_first_handoff_counts_as_driving():
    chassis = Chassis()
    chassis.tick(FORWARD, 2)
    chassis.install()  # still HOLDING until the handoff time
    chassis.tick(FORWARD, 12)
    assert chassis.planner.calls[-1][0] == "resume"


def test_released_stick_stops_until_the_chassis_leaves_track():
    chassis = driving()
    chassis.tick(NEUTRAL, 1)
    assert isinstance(chassis.sent[-1], ct.Stop) and chassis.sent[-1].sequence == 2
    chassis.tick(NEUTRAL, 6)  # lost: repeated with a new sequence
    assert chassis.sent[-1].sequence == 3
    chassis.stopped_by_chassis(16, phase=ct.STOPPING)
    count = len(chassis.sent)
    chassis.tick(NEUTRAL, 20)
    assert len(chassis.sent) == count and not chassis.teleop.stopping


def test_release_before_the_receipt_also_stops():
    chassis = Chassis()
    chassis.tick(FORWARD, 2)
    chassis.tick(NEUTRAL, 1)
    chassis.install()
    chassis.tick(NEUTRAL, 1)
    assert isinstance(chassis.sent[-1], ct.Stop)


def test_direction_change_stops_then_starts_from_rest():
    chassis = driving()
    FakePlanner.status = ct.NEEDS_STOP
    try:
        chassis.tick((-0.3, 0.0, 0.0), 13)
    finally:
        FakePlanner.status = ct.READY
    assert isinstance(chassis.sent[-1], ct.Stop)
    chassis.stopped_by_chassis(16, phase=ct.STOPPING)
    chassis.tick((-0.3, 0.0, 0.0), 5)
    assert isinstance(chassis.sent[-1], ct.Stop)
    chassis.report(phase=ct.HOLDING, measured_stopped=False)
    chassis.tick((-0.3, 0.0, 0.0), 5)
    assert isinstance(chassis.sent[-1], ct.Stop)  # not before the wheels are measured at rest
    chassis.report(measured_stopped=True)
    chassis.tick((-0.3, 0.0, 0.0), 3)
    assert (chassis.sent[-1].epoch, chassis.sent[-1].sequence) == (2, 1)
    assert chassis.planner.calls[-1] == ("start", (-0.3, 0.0, 0.0))


def test_chassis_that_stopped_by_itself_needs_a_neutral_stick():
    chassis = driving()
    chassis.stopped_by_chassis(17)
    count = len(chassis.sent)
    chassis.tick(FORWARD, 20)
    assert len(chassis.sent) == count
    assert "松开摇杆" in chassis.teleop.note
    chassis.tick(NEUTRAL, 1)
    chassis.tick(FORWARD, 3)
    assert len(chassis.sent) == count + 1


def test_rejected_change_keeps_the_motion_and_a_second_rejection_stops():
    chassis = driving()
    chassis.tick((0.3, 0.05, 0.0), 13)
    chassis.receipt(ct.REJECTED, ct.STOP_RESERVE)
    chassis.tick((0.3, 0.05, 0.0), 13)
    assert chassis.planner.calls[-1][3] is False
    chassis.receipt(ct.CANCELED, ct.STOP_RESERVE)
    chassis.tick((0.3, 0.05, 0.0), 1)
    assert isinstance(chassis.sent[-1], ct.Stop)
    assert "停车余量不足" in chassis.teleop.note


def test_rejected_start_is_reported_and_not_retried_while_held():
    chassis = Chassis()
    chassis.tick(FORWARD, 2)
    chassis.receipt(ct.REJECTED, 7)
    chassis.tick(FORWARD, 30)
    assert len(chassis.sent) == 1
    assert "时钟未确认" in chassis.teleop.note


def test_missing_receipt_stops():
    chassis = Chassis()
    chassis.tick(FORWARD, 30)
    assert "没有回应" in chassis.teleop.note
    assert len(chassis.sent) == 1


def test_stale_state_sends_nothing():
    chassis = driving()
    chassis.tick(FORWARD, 11, report=False)
    count = len(chassis.sent)
    chassis.tick(FORWARD, 40, report=False)
    assert len(chassis.sent) == count


def test_motion_of_another_sender_is_ended_before_driving():
    chassis = Chassis()
    chassis.report(phase=ct.TRACK, timeline_revision=41, last_consumed_sequence=41)
    chassis.tick(FORWARD, 2)
    assert chassis.sent == [ct.Stop(bytes(range(16)), 1, 42)]


def test_stop_by_another_sender_is_named_and_needs_a_neutral_stick():
    chassis = driving()
    chassis.stopped_by_chassis(ct.STOP_REQUESTED)
    assert "其他程序" in chassis.teleop.note
    count = len(chassis.sent)
    chassis.tick(FORWARD, 30)
    assert len(chassis.sent) == count
    chassis.tick(NEUTRAL)
    chassis.tick(FORWARD, 2)
    assert len(chassis.sent) == count + 1


def test_nobody_receiving_is_reported():
    chassis = Chassis()
    chassis.receives = False
    chassis.tick(FORWARD, 3)
    assert chassis.sent == [] and "未连接" in chassis.teleop.note


def test_new_activation_forgets_the_old_plan():
    chassis = driving()
    chassis.report(
        activation_session=SimpleNamespace(uuid=bytes(range(1, 17))),
        epoch=1,
        timeline_revision=0,
        last_consumed_sequence=0,
        phase=ct.HOLDING,
    )
    count = len(chassis.sent)
    chassis.tick(FORWARD, 5)
    assert len(chassis.sent) == count  # the configuration of the new activation is not here yet
    assert "配置" in chassis.teleop.note
