"""Test doubles — let unit tests run without arm_api running."""
from __future__ import annotations

import dataclasses
import socket
from typing import Any

from moveit_arm_node.arm_bridge import GRIPPER_CMDS, MOTION_CMDS, ArmReply, ArmView
from moveit_arm_node.fake_arm_api import FakeArmApi


def arm_capabilities(*, gripper: bool = True) -> dict[str, Any]:
    """An arm_api 1.0 ``capabilities`` object (the toy server's four-joint arm)."""
    fake = FakeArmApi(gripper=gripper)
    try:
        caps: dict[str, Any] = fake.handle({"cmd": "capabilities"})["capabilities"]
        return caps
    finally:
        fake.stop()


def arm_status(*, gripper: bool = True, latch_reason: str | None = None) -> dict[str, Any]:
    """An arm_api 1.0 ``status`` object; ``latch_reason`` set = the gate is latched."""
    fake = FakeArmApi(gripper=gripper)
    try:
        status: dict[str, Any] = fake.handle({"cmd": "status"})["status"]
    finally:
        fake.stop()
    if latch_reason is not None:
        status["gate"].update(latched=True, latch_reason=latch_reason)
    return status


def closed_udp_port() -> int:
    """A loopback UDP port nobody listens on."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return int(port)


class FakeArmBridge:
    """An ArmBridge whose replies and view are set by the test; records what the node sends.

    ``sent`` holds ``(arm_api command, fields)`` in order. Motion and gripper commands get a
    ``motion_id`` when they have none, as on the wire.
    """

    def __init__(self) -> None:
        self.sent: list[tuple[str, dict[str, Any]]] = []
        self.polls = 0
        self.move_reply: ArmReply | None = None  # None: accepted, with the motion_id sent
        self.reply = ArmReply(ok=True, result="ok")  # stop / estop
        self.lookups: dict[str, ArmReply] = {}  # motion_id -> reply; else the view's record
        self._view = ArmView(status=None, age_s=None, error=None, capabilities=None)
        self._ids = 0

    def move(self, cmd: str, **fields: Any) -> ArmReply:
        if self.move_reply is not None and not self.move_reply.sent:
            return self.move_reply  # it never went out
        if fields.get("motion_id") is None:
            self._ids += 1
            fields["motion_id"] = f"m{self._ids}"
        self.sent.append((cmd, dict(fields)))
        if self.move_reply is not None:
            return self.move_reply
        return ArmReply(ok=True, result="ok", motion_id=fields["motion_id"])

    def lookup(self, motion_id: str) -> ArmReply:
        self.sent.append(("motion", {"motion_id": motion_id}))
        if motion_id in self.lookups:
            return self.lookups[motion_id]
        record = self._view.record(motion_id)
        if record is None:
            return ArmReply(ok=False, result="not_found", reason="no such motion in the history")
        return ArmReply(ok=True, result="ok", motion_id=motion_id, motion=record)

    def stop(self, *, motion_id: str | None = None) -> ArmReply:
        self.sent.append(("stop", {} if motion_id is None else {"motion_id": motion_id}))
        return self.reply

    def estop(self, reason: str) -> ArmReply:
        self.sent.append(("estop", {"reason": reason}))
        return self.reply

    def poll(self) -> None:
        self.polls += 1

    def view(self) -> ArmView:
        return self._view

    # test controls
    def set_view(
        self,
        status: dict[str, Any] | None,
        capabilities: Any = ...,
        age_s: float = 0.0,
        error: str | None = None,
    ) -> None:
        """The view the next reads get. ``capabilities`` left out: the current ones, or
        ``arm_capabilities()`` when there are none yet; ``None``: never read."""
        if capabilities is ...:
            capabilities = self._view.capabilities or arm_capabilities()
        self._view = ArmView(
            status=status,
            age_s=age_s if status is not None else None,
            error=error,
            capabilities=capabilities,
        )

    def finish(self, motion_id: str, state: str, reason: str = "", **extra: Any) -> None:
        """Put the final record of a motion sent through ``move`` into the view's status."""
        moves = [(c, f) for c, f in self.sent
                 if c in MOTION_CMDS + GRIPPER_CMDS and f.get("motion_id") == motion_id]
        if not moves:
            raise ValueError(f"no motion {motion_id!r} was sent")
        cmd, fields = moves[-1]
        plan_only = bool(fields.get("plan_only"))
        resource = "gripper" if cmd in GRIPPER_CMDS else "arm"
        record = {
            "motion_id": motion_id, "cmd": cmd, "resource": resource, "state": state,
            "phase": "done", "plan_only": plan_only, "executed": not plan_only,
            "reason": reason, "age_s": 0.1, **extra,
        }
        status = dict(self._view.status or arm_status())
        status["gripper_motion" if resource == "gripper" else "motion"] = record
        self._view = dataclasses.replace(self._view, status=status,
                                         age_s=self._view.age_s or 0.0)
