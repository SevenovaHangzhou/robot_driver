"""ELECTRI-254: the one automatic startup reset retries only while enable_manager is not ready."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integ_bringup.startup_reset import reset_once  # noqa: E402


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def run(answers, deadline_s=60.0):
    clock, calls = Clock(), iter(answers)
    return reset_once(lambda: next(calls), deadline_s=deadline_s, clock=clock, sleep=clock.sleep)


def test_success_after_the_controller_becomes_active():
    answers = [
        None,
        (False, "controller_inactive"),
        (False, "operation_in_progress"),
        (True, "success"),
    ]
    assert run(answers) == (True, "success", 4)


def test_a_definite_failure_is_not_retried():
    assert run([(False, "fault_reset_timeout"), (True, "success")]) == (
        False,
        "fault_reset_timeout",
        1,
    )
    assert run([(False, "emergency_stop")]) == (False, "emergency_stop", 1)


def test_gives_up_at_the_deadline():
    assert run([None] * 10, deadline_s=3.0) == (False, "timeout", 4)
    assert run([(False, "device_offline")] * 10, deadline_s=2.0) == (False, "device_offline", 3)
