"""Exercise isolated in-process endpoint adapters without a ROS node."""

import asyncio

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from integ_operator_web.runtime.services import RUNTIME, bind


def test_apps_are_isolated_and_callbacks_survive_http_lifecycle():
    async def scenario():
        apps = [web.Application(), web.Application()]
        calls = [[], []]
        endpoints = [
            bind(
                app,
                "/Arm",
                command=lambda kind, connection, body, i=i: calls[i].append(
                    (kind, connection, body)
                ),
            )
            for i, app in enumerate(apps)
        ]
        clients = [TestClient(TestServer(app)) for app in apps]
        try:
            for client in clients:
                await client.start_server()
            endpoints[0].command("stop", "owner", {})
            assert calls == [[("stop", "owner", {})], []]
            await clients[0].close()
            endpoints[0].command("stop", "owner", {})
            endpoints[1].command("release", "other", {})
            assert calls == [
                [("stop", "owner", {}), ("stop", "owner", {})],
                [("release", "other", {})],
            ]
        finally:
            for client in clients:
                await client.close()

    asyncio.run(scenario())


def test_readonly_endpoint_has_no_command_and_duplicate_registration_fails():
    app = web.Application()
    calls = []
    endpoint = bind(app, "/Arm", command=lambda *args: calls.append(args))
    status = bind(app, "/Status", snapshot=lambda _: {"connected": False})

    with pytest.raises(RuntimeError, match="does not expose snapshots"):
        endpoint.snapshot()
    assert status.snapshot() == {"connected": False}
    with pytest.raises(RuntimeError, match="does not accept commands"):
        status.command("enable", "owner", {})
    with pytest.raises(ValueError, match="duplicate"):
        bind(app, "/Arm", command=lambda *_: None)
    assert app[RUNTIME]._bindings["/Arm"] is endpoint
    assert not calls
