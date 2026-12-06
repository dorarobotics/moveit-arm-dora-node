"""Mode C state types — mirror what the dora `state` topic emits."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


def _tuple(value: Any) -> tuple[Any, ...] | None:
    return None if value is None else tuple(value)


@dataclass(frozen=True)
class RobotState:
    """One message of the ``state`` stream. Mirrors ``MoveItArmNode.state_snapshot()``.

    The arm's parts are None while arm_api is not connected (``arm_api["connected"]``).
    """

    robot_id: str
    estopped: bool  # the node's latch, or a latch at the robot
    estop_reason: str | None = None  # the node's reason, or "arm_api:<latch_reason>"
    controller_holder: str | None = None
    joint_names: tuple[str, ...] | None = None
    joint_positions: tuple[float, ...] | None = None  # rad, in joint_names order
    tool_pose: dict[str, Any] | None = None  # {"position", "orientation" (xyzw), "frame"}
    gripper: dict[str, Any] | None = None  # {"position" 0..1 (1 open), "state", "fault"}
    motion: dict[str, Any] | None = None  # {"motion_id", "cmd", "state", "phase", "reason"}
    gripper_motion: dict[str, Any] | None = None  # the same, for the gripper
    arm_api: dict[str, Any] | None = None  # {"connected", "error", "robot", "instance_id", ...}
    seq: int | None = None

    @classmethod
    def from_snapshot(cls, snap: dict[str, Any]) -> RobotState:
        return cls(
            robot_id=snap["robot_id"],
            estopped=bool(snap["estopped"]),
            estop_reason=snap.get("estop_reason"),
            controller_holder=snap.get("controller_holder"),
            joint_names=_tuple(snap.get("joint_names")),
            joint_positions=_tuple(snap.get("joint_positions")),
            tool_pose=snap.get("tool_pose"),
            gripper=snap.get("gripper"),
            motion=snap.get("motion"),
            gripper_motion=snap.get("gripper_motion"),
            arm_api=snap.get("arm_api"),
            seq=snap.get("seq"),
        )
