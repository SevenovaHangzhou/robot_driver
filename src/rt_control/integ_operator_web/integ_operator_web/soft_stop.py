"""Soft stop on every page: ``/rt/soft_stop``, its release and its state (ELECTRI-314).

enable_manager owns the latch; this only forwards explicit requests and shows its state. Stopping
needs a login but no control lease. Nothing is retried.
"""

from __future__ import annotations

import asyncio
import json
import threading

from aiohttp import web
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rt_control_interfaces.msg import SoftStopState
from std_srvs.srv import Trigger

from .session import same_origin

SERVICES = {"stop": "/rt/soft_stop", "release": "/rt/soft_stop/release"}
STATE_TOPIC = "/rt/soft_stop/state"
CALL_TIMEOUT_S = 2.0
MAX_BODY_BYTES = 256
STATES = {
    SoftStopState.NORMAL: "normal",
    SoftStopState.STOPPING: "stopping",
    SoftStopState.HELD: "held",
    SoftStopState.UNCONFIRMED: "unconfirmed",
}


class SoftStop:
    """ROS side; ``on_latched`` runs in the node's executor each time a new latch is seen."""

    def __init__(self, node, on_latched=None) -> None:
        self._node = node
        self._on_latched = on_latched
        self._lock = threading.Lock()
        self._state = None
        self._clients = {
            action: node.create_client(Trigger, name) for action, name in SERVICES.items()
        }
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(SoftStopState, STATE_TOPIC, self._on_state, latched)

    def _on_state(self, message) -> None:
        state = {
            "state": STATES.get(message.state, "unknown"),
            "groups": list(message.groups),
            "waiting": list(message.waiting),
        }
        with self._lock:
            before = self._state
            self._state = state
        stopped_before = before is not None and before["state"] != "normal"
        if state["state"] != "normal" and not stopped_before and self._on_latched is not None:
            self._on_latched()

    def status(self) -> dict:
        # The retained state of a control stack that has gone says nothing about the robot.
        available = (
            all(client.service_is_ready() for client in self._clients.values())
            and self._node.count_publishers(STATE_TOPIC) > 0
        )
        with self._lock:
            state = self._state
        if not available or state is None:
            return {"available": False, "state": "unknown", "groups": [], "waiting": []}
        return {"available": True, **state}

    def request(self, action: str) -> tuple[bool, str]:
        """Blocking; call from a worker thread."""
        client = self._clients[action]
        if not client.service_is_ready():
            return False, "软急停服务不可用（控制栈未运行）"
        done = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(CALL_TIMEOUT_S):
            client.remove_pending_request(future)
            return False, "软急停服务响应超时，结果未知；没有自动重发"
        result = future.result()
        return bool(result.success), result.message


class SoftStopRoutes:
    def __init__(self, backend, sessions, audit) -> None:
        self._backend = backend
        self._sessions = sessions
        self._audit = audit

    def add_routes(self, app: web.Application) -> None:
        app.router.add_get("/api/soft_stop", self._status)
        app.router.add_post("/api/soft_stop", self._request)

    def _session(self, request: web.Request) -> str:
        session = self._sessions.session_of(request)
        if session is None:
            raise web.HTTPUnauthorized(text="login required")
        return session

    async def _status(self, request: web.Request) -> web.Response:
        self._session(request)
        return web.json_response(self._backend.status())

    async def _request(self, request: web.Request) -> web.Response:
        if not same_origin(request):
            raise web.HTTPForbidden(text="cross-origin request rejected")
        session = self._session(request)
        body = await request.content.read(MAX_BODY_BYTES)
        try:
            action = json.loads(body)["action"]
        except (ValueError, KeyError, TypeError):
            action = None
        if not isinstance(action, str) or action not in SERVICES:
            raise web.HTTPBadRequest(text="action must be stop or release")
        ok, message = await asyncio.get_running_loop().run_in_executor(
            None, self._backend.request, action
        )
        self._audit.record(
            "soft_stop_" + action,
            {},
            ok=ok,
            message=message,
            error="" if ok else "soft_stop_failed",
            session=session,
            client=request.remote or "",
        )
        return web.json_response({"ok": ok, "message": message, **self._backend.status()})
