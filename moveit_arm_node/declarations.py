"""SPEC-V1 verb list, capabilities advert and arm declaration, from arm_api capabilities.

Pure functions: no I/O, no dora import.
"""

from __future__ import annotations

import copy
from collections.abc import Iterable
from typing import Any

VENDOR = "dora_moveit"
_P = f"vendor.{VENDOR}.arm."

# SPEC verb -> arm_api command whose presence (with "app" in its ports) advertises it.
VERB_CMDS: dict[str, str] = {
    _P + "motion.move_to_named": "move_named",
    _P + "motion.move_to_joint_state": "move_joints",
    _P + "motion.move_to_pose": "move_pose",
    _P + "motion.move_relative": "move_relative",
    _P + "motion.stop": "stop",
    _P + "gripper.set": "gripper",
    _P + "gripper.open": "gripper_open",
    _P + "gripper.close": "gripper_close",
    _P + "state.describe": "capabilities",
    _P + "state.get": "status",
    "robot.estop": "estop",
}
NODE_LOCAL_VERBS = ("robot.heartbeat", "robot.release_control", "robot.get_capabilities")
# Advertised even before capabilities are known.
SAFETY_VERBS = ("robot.estop", _P + "motion.stop")

TIERS: dict[str, str] = {
    **{v: "observe" for v in NODE_LOCAL_VERBS},
    **{v: "observe" for v in VERB_CMDS if ".state." in v},
    **{v: "safe_motion" for v in VERB_CMDS if ".motion." in v or ".gripper." in v},
    "robot.estop": "emergency_override",
}


def _on_app_port(capabilities: dict[str, Any], command: str) -> bool:
    commands = capabilities.get("commands")
    if not isinstance(commands, dict):
        return False
    entry = commands.get(command)
    if not isinstance(entry, dict):
        return False
    ports = entry.get("ports")
    return isinstance(ports, list) and "app" in ports


def advertised_verbs(capabilities: dict[str, Any] | None) -> list[str]:
    verbs = set(NODE_LOCAL_VERBS) | set(SAFETY_VERBS)
    if capabilities is not None:
        verbs |= {v for v, cmd in VERB_CMDS.items() if _on_app_port(capabilities, cmd)}
    return sorted(verbs)


def arm_declaration(capabilities: dict[str, Any]) -> dict[str, Any]:
    chains = capabilities.get("chains") or []
    chain: dict[str, Any] = next((c for c in chains if c.get("commandable")), {})
    decl = {
        "robot": capabilities.get("robot"),
        "arm_api": capabilities.get("version"),
        "instance_id": capabilities.get("instance_id"),
        "description_sha256": capabilities.get("description_sha256"),
        "chain": chain.get("name"),
        "joints": chain.get("joints", []),
        "named_poses": chain.get("named_poses", []),
        "end_effector": capabilities.get("end_effector"),
        "limits": capabilities.get("limits"),
        "frames": capabilities.get("frames"),
        "units": capabilities.get("units"),
    }
    return copy.deepcopy(decl)


def capabilities_advert(
    robot_id: str,
    heartbeat_timeout_ms: int,
    capabilities: dict[str, Any] | None,
    registered: Iterable[str],
) -> dict[str, Any]:
    have = set(registered)
    return {
        "spec_version": "1.0.0",
        "vendor": VENDOR,
        "model": (capabilities.get("robot") if capabilities is not None else None) or "arm",
        "robot_id": robot_id,
        "heartbeat_timeout_ms": heartbeat_timeout_ms,
        "safety": {"heartbeat_timeout_ms": heartbeat_timeout_ms},
        "commands": [
            {"verb": v, "safety_tier": TIERS[v]} for v in advertised_verbs(capabilities) if v in have
        ],
        "streams": ["state", "capabilities", "safety_event"],
        "arm": arm_declaration(capabilities) if capabilities is not None else None,
    }
