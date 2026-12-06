#!/usr/bin/env python3
"""Mode B driver — a scripted octos stand-in.

Every tick: one robot.heartbeat, plus the next step of SCRIPT (None = just heartbeat).
A motion or gripper verb is answered when its motion has ended; printer.py shows the replies.
"""
from __future__ import annotations

import json
import os
import uuid
from datetime import datetime, timezone
from typing import Any

import pyarrow as pa
from dora import Node

TARGET = os.environ.get("TARGET", "arm-demo")

SCRIPT: list[tuple[str, dict[str, Any]] | None] = [
    ("robot.get_capabilities", {}),
    ("vendor.dora_moveit.arm.state.describe", {}),
    ("vendor.dora_moveit.arm.motion.move_to_named",
     {"name": "home", "control_source": "cmd_driver"}),
    ("vendor.dora_moveit.arm.state.get", {}),
    ("vendor.dora_moveit.arm.motion.move_relative",
     {"direction": "up", "distance": 0.03, "control_source": "cmd_driver"}),
    ("vendor.dora_moveit.arm.gripper.close", {"control_source": "cmd_driver"}),
    ("vendor.dora_moveit.arm.motion.stop", {}),
    ("robot.estop", {"reason": "demo"}),
    # Refused (VENDOR_ERROR "node is estopped: demo"): the node's latch lasts until it restarts.
    ("vendor.dora_moveit.arm.motion.move_to_named",
     {"name": "ready", "control_source": "cmd_driver"}),
]


def envelope(verb: str, params: dict[str, Any]) -> pa.Array:
    env = {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": TARGET,
        "request_id": str(uuid.uuid4()),
        "ts": datetime.now(timezone.utc).isoformat(),
        "params": params,
    }
    return pa.array([json.dumps(env)])


def main() -> None:
    node = Node()
    step = 0
    for event in node:
        if event["type"] != "INPUT":
            continue
        node.send_output("cmd_request", envelope("robot.heartbeat", {}))
        if step < len(SCRIPT) and SCRIPT[step] is not None:
            verb, params = SCRIPT[step]  # type: ignore[misc]
            node.send_output("cmd_request", envelope(verb, params))
        step += 1


if __name__ == "__main__":
    main()
