"""Direct in-process endpoint adapters for the operator Web application.

Each aiohttp application owns its own callback registry. The registry does not
serialize hardware operations; existing page locks and operation barriers remain
the only business-state authorities.
"""

from dataclasses import dataclass
from typing import Callable, Optional


CommandCallback = Callable[[str, str, object], object]
SnapshotCallback = Callable[[str], object]
RUNTIME = "console_runtime"


@dataclass(frozen=True)
class Endpoint:
    command_callback: Optional[CommandCallback] = None
    snapshot_callback: Optional[SnapshotCallback] = None

    def command(self, kind, connection, body):
        if self.command_callback is None:
            raise RuntimeError("endpoint does not accept commands")
        return self.command_callback(kind, connection, body)

    def snapshot(self, connection=""):
        if self.snapshot_callback is None:
            raise RuntimeError("endpoint does not expose snapshots")
        return self.snapshot_callback(connection)


class ConsoleRuntime:
    def __init__(self):
        self._bindings: dict[str, Endpoint] = {}

    def bind(self, name, command=None, snapshot=None):
        if name in self._bindings:
            raise ValueError(f"duplicate service registration: {name}")
        endpoint = Endpoint(command, snapshot)
        self._bindings[name] = endpoint
        return endpoint


def bind(app, name, *, command=None, snapshot=None):
    runtime = app.setdefault(RUNTIME, ConsoleRuntime())
    return runtime.bind(name, command, snapshot)
