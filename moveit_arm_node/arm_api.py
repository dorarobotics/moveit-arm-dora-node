"""Client of dora-moveit's arm_api 1.0 (the application port of its ``arm_command`` node).

dora-moveit and this node run in separate dataflows and meet only on this interface: one JSON
request per UDP datagram to the application port (``127.0.0.1:9989`` on the robot), one JSON
reply back (contract: ``docs/ARM_API.md`` in dora-moveit). Standard library only; no dora import.

The application port takes ``capabilities``, ``status``, ``motion``, the ``move_*`` and
``gripper*`` commands, ``stop`` and ``estop``. ``release`` of a latched e-stop belongs to the
people at the robot (operator port): this client refuses to send it and has no method for it.

    api = ArmApiClient("127.0.0.1:9989")
    r = api.move_named("home")          # r["result"]: ok / busy / estop_active / gate_unknown ...
    api.motion(r["motion_id"])["motion"]["state"]   # ACTIVE, SUCCEEDED, ABORTED or CANCELED
    api.stop(); api.estop()
"""
from __future__ import annotations

import ipaddress
import itertools
import json
import os
import socket
import threading
import time
from collections.abc import Mapping, Sequence
from typing import Any

DEFAULT_ADDR = "127.0.0.1:9989"
TERMINAL_STATES = frozenset({"SUCCEEDED", "ABORTED", "CANCELED"})


class ArmApiError(RuntimeError):
    """No usable reply: nothing listens on the port, no reply came in time, or it was not a JSON object."""


def parse_addr(text: str) -> tuple[str, int]:
    """``"host:port"`` -> ``(host, port)``. The host must be IPv4 loopback (127.0.0.0/8) or
    ``localhost``, since the client's socket is IPv4; the port 1..65535."""
    host, sep, port = text.strip().rpartition(":")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f"expected host:port, got {text!r}")
    try:
        loopback = host == "localhost" or ipaddress.IPv4Address(host).is_loopback
    except ValueError:
        loopback = False
    if not loopback:
        raise ValueError(f"arm_api is a loopback interface reached over IPv4; {host!r} is not "
                         "an IPv4 loopback host (127.x.x.x or localhost)")
    return host, int(port)


class ArmApiClient:
    """Blocking request/reply client. Thread-safe: every request uses its own socket."""

    def __init__(self, addr: str = DEFAULT_ADDR, timeout_s: float = 1.0) -> None:
        self.host, self.port = parse_addr(addr)
        self.timeout_s = float(timeout_s)
        self._ids = itertools.count(1)
        self._id_lock = threading.Lock()
        self._prefix = f"ma{os.getpid() % 100000}"

    @property
    def addr(self) -> str:
        return f"{self.host}:{self.port}"

    def request(self, cmd: str, **fields: Any) -> dict[str, Any]:
        """Send one request; return arm_api's reply (whatever its ``result``).

        Raises ValueError for ``release`` or a non-finite number (nothing is sent), and
        ArmApiError when nothing usable answers."""
        if cmd == "release":
            raise ValueError("release belongs to the people at the robot; this client never sends it")
        with self._id_lock:
            rid = f"{self._prefix}-{next(self._ids)}"
        data = json.dumps({**fields, "cmd": cmd, "id": rid}, allow_nan=False).encode()
        deadline = time.monotonic() + self.timeout_s
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                # Connected: a closed port fails at once ("connection refused"), no timeout wait.
                sock.connect((self.host, self.port))
                sock.send(data)
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    sock.settimeout(remaining)
                    reply = self._decode(sock.recv(65536), cmd)
                    if reply.get("id") in (rid, None):
                        return reply
            except TimeoutError:
                pass
            except OSError as exc:
                raise ArmApiError(f"arm_api not reachable on {self.addr} ({cmd}): {exc}") from None
        raise ArmApiError(f"no reply from arm_api on {self.addr} within {self.timeout_s:g} s ({cmd})")

    def _decode(self, raw: bytes, cmd: str) -> dict[str, Any]:
        try:
            reply = json.loads(raw)
        except ValueError:
            reply = None
        if not isinstance(reply, dict):
            raise ArmApiError(f"arm_api on {self.addr} sent a reply that is not a JSON object ({cmd})")
        return reply

    def _section(self, cmd: str, key: str) -> dict[str, Any]:
        reply = self.request(cmd)
        section = reply.get(key)
        if not reply.get("ok") or not isinstance(section, dict):
            why = f"{reply.get('result')} {reply.get('reason', '')}".rstrip()
            raise ArmApiError(f"{cmd} refused by arm_api: {why}")
        return section

    def capabilities(self) -> dict[str, Any]:
        """The ``capabilities`` object. Raises ArmApiError unless the reply is ok."""
        return self._section("capabilities", "capabilities")

    def status(self) -> dict[str, Any]:
        """The ``status`` object. Raises ArmApiError unless the reply is ok."""
        return self._section("status", "status")

    def motion(self, motion_id: str) -> dict[str, Any]:
        return self.request("motion", motion_id=motion_id)

    @staticmethod
    def _opts(plan_only: bool = False, motion_id: str | None = None) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if plan_only:
            out["plan_only"] = True
        if motion_id is not None:
            out["motion_id"] = motion_id
        return out

    def move_named(
        self, name: str, *, plan_only: bool = False, motion_id: str | None = None
    ) -> dict[str, Any]:
        return self.request("move_named", name=name, **self._opts(plan_only, motion_id))

    def move_joints(
        self,
        positions: Sequence[float] | None = None,
        joints: Mapping[str, float] | None = None,
        *,
        plan_only: bool = False,
        motion_id: str | None = None,
    ) -> dict[str, Any]:
        """Joint targets (rad) as ``positions`` in joint order or as ``joints`` by name; exactly one."""
        if (positions is None) == (joints is None):
            raise ValueError("give exactly one of positions and joints")
        fields: dict[str, Any] = {}
        if positions is not None:
            fields["positions"] = [float(v) for v in positions]
        if joints is not None:
            fields["joints"] = {str(k): float(v) for k, v in joints.items()}
        return self.request("move_joints", **fields, **self._opts(plan_only, motion_id))

    def move_pose(
        self,
        position: Sequence[float],
        orientation: Sequence[float] | None = None,
        *,
        plan_only: bool = False,
        motion_id: str | None = None,
    ) -> dict[str, Any]:
        fields: dict[str, Any] = {"position": [float(v) for v in position]}
        if orientation is not None:
            fields["orientation"] = [float(v) for v in orientation]
        return self.request("move_pose", **fields, **self._opts(plan_only, motion_id))

    def move_relative(
        self,
        dx: float = 0.0,
        dy: float = 0.0,
        dz: float = 0.0,
        *,
        plan_only: bool = False,
        motion_id: str | None = None,
    ) -> dict[str, Any]:
        return self.request(
            "move_relative", dx=float(dx), dy=float(dy), dz=float(dz), **self._opts(plan_only, motion_id)
        )

    @staticmethod
    def _gripper_opts(effort: float | None, motion_id: str | None) -> dict[str, Any]:
        out = ArmApiClient._opts(motion_id=motion_id)
        if effort is not None:
            out["effort"] = float(effort)
        return out

    def gripper(
        self, position: float, *, effort: float | None = None, motion_id: str | None = None
    ) -> dict[str, Any]:
        return self.request("gripper", position=float(position), **self._gripper_opts(effort, motion_id))

    def gripper_open(
        self, *, effort: float | None = None, motion_id: str | None = None
    ) -> dict[str, Any]:
        return self.request("gripper_open", **self._gripper_opts(effort, motion_id))

    def gripper_close(
        self, *, effort: float | None = None, motion_id: str | None = None
    ) -> dict[str, Any]:
        return self.request("gripper_close", **self._gripper_opts(effort, motion_id))

    def stop(self, motion_id: str | None = None) -> dict[str, Any]:
        return self.request("stop", **self._opts(motion_id=motion_id))

    def estop(self, reason: str | None = None) -> dict[str, Any]:
        return self.request("estop", **({"reason": reason} if reason is not None else {}))
