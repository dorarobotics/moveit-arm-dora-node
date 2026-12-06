"""ArmBridge: between the node's verbs and dora-moveit's arm_api 1.0 (application port).

Verb handlers call the bridge and get arm_api's answer back as an :class:`ArmReply`; the
runtime polls ``status`` into the bridge (5 Hz) and the verbs read the latest :class:`ArmView`.
The bridge reads ``capabilities`` once per ``instance_id`` and checks that the port it talks to
is the application port of an arm_api 1.x server. If that check fails the bridge goes silent
until the node restarts: it keeps its error, drops the capabilities and sends nothing more.
"""
from __future__ import annotations

import logging
import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Protocol

from moveit_arm_node.arm_api import ArmApiClient, ArmApiError

logger = logging.getLogger(__name__)

FRESH_S = 2.0  # a status older than this (or a failed poll) means the arm is not connected
UNREACHABLE = "unreachable"  # ArmReply.result when arm_api did not answer
REFUSED_PORT = "refused_port"  # the port is not the application port of a standalone arm_api
UNSUPPORTED = "unsupported"  # the server is not arm_api 1.x
MOTION_CMDS = ("move_named", "move_joints", "move_pose", "move_relative")
GRIPPER_CMDS = ("gripper", "gripper_open", "gripper_close")


@dataclass(frozen=True)
class ArmReply:
    """arm_api's answer to one command."""

    ok: bool
    # ok, busy, refused, estop_active, gate_unknown, not_found, ... or UNREACHABLE, REFUSED_PORT, UNSUPPORTED
    result: str
    reason: str = ""
    motion_id: str | None = None
    motion: dict[str, Any] | None = None
    # False: the command never went out (the capabilities could not be read first, or the
    # bridge is silent), so arm_api cannot have taken it
    sent: bool = True

    @classmethod
    def from_api(cls, reply: dict[str, Any]) -> ArmReply:
        result = str(reply.get("result") or ("ok" if reply.get("ok") else "error"))
        motion_id = reply.get("motion_id")
        motion = reply.get("motion")
        return cls(
            ok=result == "ok",
            result=result,
            reason=str(reply.get("reason") or ""),
            motion_id=str(motion_id) if motion_id else None,
            motion=motion if isinstance(motion, dict) else None,
        )

    @classmethod
    def unreachable(cls, why: str, *, sent: bool = True) -> ArmReply:
        return cls(ok=False, result=UNREACHABLE, reason=why, sent=sent)


@dataclass(frozen=True)
class ArmView:
    """The latest status polled from arm_api, with how old it is."""

    status: dict[str, Any] | None  # the last status received; None = never
    age_s: float | None  # seconds since it was received
    error: str | None  # why the last poll failed (or the port check); None when it succeeded
    capabilities: dict[str, Any] | None

    @property
    def connected(self) -> bool:
        return (
            self.error is None
            and self.age_s is not None
            and self.age_s <= FRESH_S
            and self.capabilities is not None
        )

    def part(self, name: str) -> dict[str, Any] | None:
        """One part of the status (joints, tool_pose, gripper, gate, motion, ...), as last received."""
        value = (self.status or {}).get(name)
        return value if isinstance(value, dict) else None

    def record(self, motion_id: str) -> dict[str, Any] | None:
        """The arm or gripper motion record with this id, when the status carries it."""
        for key in ("motion", "gripper_motion"):
            rec = self.part(key)
            if rec is not None and rec.get("motion_id") == motion_id:
                return rec
        return None

    def summary(self) -> dict[str, Any]:
        """The ``arm_api`` section of the state stream."""
        status = self.status or {}
        gate = self.part("gate") or {}
        out: dict[str, Any] = {
            "connected": self.connected,
            "error": None if self.connected else self._why_not_connected(),
        }
        if not self.connected:
            return out
        out.update(
            robot=status.get("robot"),
            instance_id=status.get("instance_id"),
            latched=gate.get("latched"),
            latch_reason=gate.get("latch_reason"),
            stop=gate.get("stop"),
            estop_state=gate.get("estop_state"),
            stale=list(status.get("stale", [])),
        )
        return out

    def _why_not_connected(self) -> str:
        if self.error:
            return self.error
        if self.age_s is None or self.capabilities is None:
            return "no status from arm_api yet"
        return f"last status from arm_api is {self.age_s:.1f} s old"


class ArmBridge(Protocol):
    def move(self, cmd: str, **fields: Any) -> ArmReply: ...
    def lookup(self, motion_id: str) -> ArmReply: ...
    def stop(self, *, motion_id: str | None = None) -> ArmReply: ...
    def estop(self, reason: str) -> ArmReply: ...
    def poll(self) -> None: ...
    def view(self) -> ArmView: ...


def _role_failure(caps: dict[str, Any], port: int) -> tuple[str, str] | None:
    """``(result, why)`` when ``caps`` do not describe the application port of arm_api 1.x on ``port``."""
    version = str(caps.get("version", ""))
    if caps.get("api") != "arm_api" or version.split(".")[0] != "1":
        return UNSUPPORTED, f"not arm_api 1.x: api={caps.get('api')!r} version={version!r}"
    ports = caps.get("ports")
    ports = ports if isinstance(ports, dict) else {}
    if ports.get("app") is None:
        return REFUSED_PORT, "arm_api's app port is off (managed mode): this node needs the app port"
    if ports.get("operator") == port:
        return REFUSED_PORT, f"port {port} is arm_api's operator port, not its app port"
    if ports.get("app") != port:
        return REFUSED_PORT, f"port {port} is not arm_api's app port ({ports.get('app')})"
    return None


class DoraMoveitArmBridge:
    """ArmBridge over an ArmApiClient (arm_command's application port)."""

    def __init__(self, client: ArmApiClient, clock: Callable[[], float] = time.monotonic) -> None:
        self._client = client
        self._clock = clock
        self._lock = threading.Lock()
        self._status: dict[str, Any] | None = None
        self._status_t: float | None = None
        self._caps: dict[str, Any] | None = None
        self._error: str | None = None
        self._refusal: tuple[str, str] | None = None  # permanent until the node restarts
        self._was_connected = False

    @property
    def addr(self) -> str:
        return self._client.addr

    # ---- capabilities and the port check ----

    def _read_capabilities(self) -> None:
        """Read and check capabilities; raises ArmApiError when arm_api does not answer."""
        caps = self._client.capabilities()
        failure = _role_failure(caps, self._client.port)
        with self._lock:
            if failure is not None:
                self._refusal = failure
                self._error = failure[1]
                self._caps = None  # never offer what the silent bridge will refuse
                logger.error("arm_api on %s refused: %s", self._client.addr, failure[1])
            else:
                self._caps = caps

    def _silent(self) -> ArmReply | None:
        with self._lock:
            refusal = self._refusal
        if refusal is None:
            return None
        return ArmReply(ok=False, result=refusal[0], reason=refusal[1], sent=False)

    def _ready(self) -> ArmReply | None:
        """None when commands may be sent; otherwise the reply to give instead."""
        if (reply := self._silent()) is not None:
            return reply
        with self._lock:
            have = self._caps is not None
        if not have:
            try:
                self._read_capabilities()
            except ArmApiError as exc:
                return ArmReply.unreachable(str(exc), sent=False)
        return self._silent()

    # ---- commands ----

    def _send(self, cmd: str, **fields: Any) -> ArmReply:
        try:
            return ArmReply.from_api(self._client.request(cmd, **fields))
        except ArmApiError as exc:
            return ArmReply.unreachable(str(exc))

    def move(self, cmd: str, **fields: Any) -> ArmReply:
        """A motion or gripper command. A missing reply is resent once with the same motion_id."""
        if cmd not in MOTION_CMDS + GRIPPER_CMDS:
            raise ValueError(f"not a motion command: {cmd!r}")
        if (blocked := self._ready()) is not None:
            return blocked
        if fields.get("motion_id") is None:  # a fixed id, so that the resend can be told from a clash
            fields["motion_id"] = f"mv{uuid.uuid4().hex[:16]}"
        reply = self._send(cmd, **fields)
        if reply.result != UNREACHABLE:
            return reply
        reply = self._send(cmd, **fields)
        if reply.result == "busy" or (reply.result == "refused" and reply.reason == "duplicate_motion_id"):
            found = self.lookup(fields["motion_id"])  # ARM_API.md, "Duplicate ids"
            if found.ok and found.motion is not None:
                logger.info("adopted motion %s after a lost reply", fields["motion_id"])
                return ArmReply(
                    ok=True, result="ok", reason="adopted",
                    motion_id=fields["motion_id"], motion=found.motion,
                )
        return reply

    def lookup(self, motion_id: str) -> ArmReply:
        if (blocked := self._ready()) is not None:
            return blocked
        return self._send("motion", motion_id=motion_id)

    def stop(self, *, motion_id: str | None = None) -> ArmReply:
        """``stop``: holds the arm and the gripper (every active motion ends CANCELED user).
        Without a motion_id it always acts; with one, only while that motion is active
        (otherwise ``not_active`` and nothing is stopped)."""
        return self._idempotent("stop", **({} if motion_id is None else {"motion_id": motion_id}))

    def estop(self, reason: str) -> ArmReply:
        return self._idempotent("estop", reason=reason)

    def _idempotent(self, cmd: str, **fields: Any) -> ArmReply:
        if (blocked := self._silent()) is not None:
            return blocked
        reply = self._send(cmd, **fields)
        if reply.result == UNREACHABLE:  # idempotent: one more try before giving up
            reply = self._send(cmd, **fields)
        return reply

    # ---- status ----

    def poll(self) -> None:
        if self._silent() is not None:
            return
        try:
            with self._lock:
                have = self._caps is not None
            if not have:
                self._read_capabilities()
                if self._silent() is not None:
                    return
            status = self._client.status()
            with self._lock:
                restarted = status.get("instance_id") != (self._caps or {}).get("instance_id")
                if restarted:
                    # The app restarted: forget the old capabilities at once, so that if the
                    # re-read fails, no command goes out before the new ones pass the check.
                    self._caps = None
            if restarted:
                self._read_capabilities()
                if self._silent() is not None:
                    return
        except ArmApiError as exc:
            with self._lock:
                self._error = str(exc)
            if self._was_connected:
                logger.warning("lost arm_api: %s", exc)
                self._was_connected = False
            return
        with self._lock:
            self._status, self._status_t, self._error = status, self._clock(), None
        if not self._was_connected:
            logger.info("connected to arm_api %s on %s", status.get("robot"), self._client.addr)
            self._was_connected = True

    def view(self) -> ArmView:
        with self._lock:
            status, t, error, caps = self._status, self._status_t, self._error, self._caps
        age = None if t is None else max(0.0, self._clock() - t)
        return ArmView(status=status, age_s=age, error=error, capabilities=caps)
