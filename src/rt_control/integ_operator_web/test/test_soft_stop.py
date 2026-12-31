"""Soft stop of the web: the HTTP route and the ROS side against a fake enable_manager."""

import asyncio
import json
from pathlib import Path
import sys
import threading
import time

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rt_control_interfaces.msg import SoftStopState
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integ_operator_web.audit import AuditLog  # noqa: E402
from integ_operator_web.session import Sessions  # noqa: E402
from integ_operator_web.soft_stop import SoftStop, SoftStopRoutes  # noqa: E402

TOKEN = "0123456789abcdef-token"
WEB_DIR = Path(__file__).resolve().parents[1] / "web"


class FakeBackend:
    def __init__(self):
        self.requests = []
        self.answer = (True, "")

    def status(self):
        return {"available": True, "state": "held", "groups": ["arms"], "waiting": []}

    def request(self, action):
        self.requests.append(action)
        return self.answer


def serve(scenario):
    async def main():
        backend, audit = FakeBackend(), AuditLog(None)
        sessions = Sessions(TOKEN, failure_delay=0.0)
        app = web.Application()
        app.router.add_post("/api/login", sessions.login)
        SoftStopRoutes(backend, sessions, audit).add_routes(app)
        client = TestClient(TestServer(app))
        await client.start_server()
        try:
            await scenario(client, backend, audit)
        finally:
            await client.close()

    asyncio.run(main())


def test_only_a_logged_in_page_of_this_origin_may_use_it():
    async def scenario(client, backend, _audit):
        assert (await client.get("/api/soft_stop")).status == 401
        assert (await client.post("/api/soft_stop", json={"action": "stop"})).status == 401
        assert (await client.post("/api/login", json={"token": TOKEN})).status == 200
        foreign = await client.post(
            "/api/soft_stop", json={"action": "stop"}, headers={"Origin": "http://elsewhere"}
        )
        assert foreign.status == 403
        for body in (b"", b"[]", b'{"action": "enable"}', b'{"action": ["stop"]}'):
            assert (await client.post("/api/soft_stop", data=body)).status == 400
        assert backend.requests == []

    serve(scenario)


def test_requests_are_forwarded_once_and_audited_with_the_refusal():
    async def scenario(client, backend, audit):
        await client.post("/api/login", json={"token": TOKEN})
        assert (await (await client.get("/api/soft_stop")).json())["state"] == "held"
        reply = await (await client.post("/api/soft_stop", json={"action": "stop"})).json()
        assert reply["ok"] is True
        backend.answer = (False, "base: joints moving")
        reply = await (await client.post("/api/soft_stop", json={"action": "release"})).json()
        assert (reply["ok"], reply["message"]) == (False, "base: joints moving")
        assert backend.requests == ["stop", "release"]
        log = json.dumps(audit.recent(), ensure_ascii=False)
        assert (
            "soft_stop_stop" in log and "soft_stop_release" in log and "base: joints moving" in log
        )

    serve(scenario)


@pytest.mark.parametrize("page", ["index.html", "arm/index.html", "status/index.html"])
def test_every_page_has_the_control(page):
    text = (WEB_DIR / page).read_text(encoding="utf-8")
    assert text.count('id="robot-soft-stop"') == 1
    assert '<script type="module" src="/static/common/soft-stop.mjs"></script>' in text


def test_ros_side_follows_the_state_and_ends_the_web_lease_once_per_latch():
    rclpy.init()
    node = rclpy.create_node("soft_stop_web_test")
    manager = rclpy.create_node("soft_stop_fake_manager")
    latches, calls = [], []
    soft_stop = SoftStop(node, on_latched=lambda: latches.append(True))
    assert soft_stop.status()["available"] is False
    assert soft_stop.request("stop")[0] is False

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(manager)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def answer(name, ok, message):
        def callback(_request, response):
            calls.append(name)
            response.success, response.message = ok, message
            return response

        return callback

    def until(condition):
        deadline = time.monotonic() + 5.0
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.01)
        return condition()

    try:
        manager.create_service(Trigger, "/rt/soft_stop", answer("stop", True, ""))
        manager.create_service(
            Trigger, "/rt/soft_stop/release", answer("release", False, "arms: joints moving")
        )
        publisher = manager.create_publisher(
            SoftStopState,
            "/rt/soft_stop/state",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def publish(state, waiting=()):
            publisher.publish(SoftStopState(state=state, groups=["arms"], waiting=list(waiting)))

        publish(SoftStopState.NORMAL)
        assert until(lambda: soft_stop.status()["state"] == "normal")
        assert latches == []
        assert soft_stop.request("stop") == (True, "")
        publish(SoftStopState.STOPPING, ["arms: joints moving"])
        assert until(lambda: soft_stop.status()["state"] == "stopping")
        assert soft_stop.status()["waiting"] == ["arms: joints moving"]
        assert soft_stop.request("release") == (False, "arms: joints moving")
        publish(SoftStopState.HELD)
        assert until(lambda: soft_stop.status()["state"] == "held")
        assert (latches, calls) == ([True], ["stop", "release"])
        # The control stack goes away: its last state must not be shown any more.
        manager.destroy_publisher(publisher)
        assert until(lambda: soft_stop.status()["available"] is False)
    finally:
        executor.shutdown()
        thread.join(timeout=2)
        node.destroy_node()
        manager.destroy_node()
        rclpy.shutdown()
