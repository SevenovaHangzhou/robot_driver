from concurrent.futures import Future
import threading
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
from integ_operator_web.head import ros_bridge
from integ_operator_web.head.ros_bridge import HeadBridge

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_head_console import ready_console  # noqa: E402


@pytest.mark.parametrize(
    "status,code,state",
    [(4, 0, "succeeded"), (4, 1, "failed"), (5, 0, "cancelled"), (6, 1, "failed")],
)
def test_head_bridge_maps_actual_action_results_after_acceptance(status, code, state):
    terminal = Future()
    accepted = Future()
    accepted.set_result(NS(accepted=True, get_result_async=lambda: terminal))
    bridge = NS(
        _client=NS(send_goal_async=lambda goal: accepted),
        _goal=None,
        _lock=threading.Lock(),
        _wait=lambda future, message: future.result(),
    )
    result = HeadBridge.publish(bridge, [0.1, 0.2])
    assert not result.done()
    terminal.set_result(NS(status=status, result=NS(error=NS(code=code, message=""))))
    assert result.result()["state"] == state


URDF = """<robot name="r"><link name="a"/><link name="b"/><link name="c"/>
<joint name="H1_joint" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/>
<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
<joint name="H2_joint" type="revolute"><parent link="b"/><child link="c"/><axis xyz="0 1 0"/>
<limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""


def reply(**value):
    return NS(values=[NS(**value)])


def test_lost_replies_are_retried_and_their_late_answers_ignored(monkeypatch):
    now, sent, removed = [100.0], [], []
    monkeypatch.setattr(ros_bridge.time, "monotonic", lambda: now[0])
    console, _, _ = ready_console()
    console.joints = ()

    def client(owner):
        def call_async(request):
            sent.append((owner, request.names, Future()))
            return sent[-1][2]

        return NS(
            service_is_ready=lambda: True,
            call_async=call_async,
            remove_pending_request=removed.append,
        )

    bridge = NS(
        console=console,
        _joint_names=(),
        _model_request=None,
        _controller_parameters=client("controller"),
        _manager_parameters=client("manager"),
    )
    bridge._received_model = lambda future: HeadBridge._received_model(bridge, future)
    HeadBridge._refresh(bridge)
    now[0] += 2.9
    HeadBridge._refresh(bridge)
    assert len(sent) == 1
    now[0] += 0.2
    HeadBridge._refresh(bridge)
    assert [s[:2] for s in sent] == [("controller", ["joints"])] * 2
    assert removed == [sent[0][2]] and "重试" in console.model_error
    sent[0][2].set_result(reply(string_array_value=["late"]))
    assert bridge._joint_names == ()
    sent[1][2].set_result(reply(string_array_value=["H1_joint", "H2_joint"]))
    HeadBridge._refresh(bridge)
    assert sent[2][:2] == ("manager", ["robot_description"])
    sent[2][2].set_result(reply(string_value="not a model"))
    assert "加载失败" in console.model_error and console.joints == ()
    HeadBridge._refresh(bridge)
    sent[3][2].set_result(reply(string_value=URDF))
    assert console.joints == ("H1_joint", "H2_joint") and console.model_error == ""
    HeadBridge._refresh(bridge)
    assert len(sent) == 4
