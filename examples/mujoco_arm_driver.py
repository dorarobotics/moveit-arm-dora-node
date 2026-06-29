#!/usr/bin/env python3
"""Pure-dora driver for the MuJoCo standalone demo — the no-octos replacement
for the ``octos_spec_bridge`` node.

In the octos dataflow (``skill_pack/dataflows/ur5e-mujoco-bridge.yaml``) the
``bridge`` node turns octos HTTP tool calls into SPEC-V1 ``cmd_request``
envelopes. This script does the same thing without octos: it emits a fixed
*scripted sequence* of cmd_request envelopes straight onto the ``cmd_request``
stream, advancing to the next step only when the matching ``cmd_response``
arrives (correlated by ``request_id``). Motion verbs return ``DEFERRED`` and the
node withholds their response until the MuJoCo motion completes, so this gives
natural one-at-a-time sequencing with no timers or sleeps.

Wire it in place of the ``bridge`` node:

    inputs:
      cmd_response: moveit_arm/cmd_response
      capabilities: moveit_arm/capabilities
    outputs:
      - cmd_request

Override the sequence/robot via env:
  ROBOT_ID        target robot_id the moveit_arm node filters on (default ur5e-001)
  ARM_HOME_POSE   named pose to home to (default "home")
"""
from __future__ import annotations

import json
import os
import uuid
from datetime import datetime, timezone
from typing import Any

import pyarrow as pa
from dora import Node

ROBOT_ID = os.environ.get("ROBOT_ID", "ur5e-001")
HOME_NAME = os.environ.get("ARM_HOME_POSE", "home")


def _build_sequence() -> list[tuple[str, dict[str, Any]]]:
    """The scripted (verb, params) steps. Edit freely — each step blocks on the
    previous step's cmd_response, so ordering is exactly as written."""
    return [
        ("vendor.moveit.arm.move_to_named", {"name": HOME_NAME}),
        (
            "vendor.moveit.arm.move_to_pose",
            {"pose": {"position": [0.4, 0.0, 0.3], "orientation": [0.0, 0.0, 0.0, 1.0]}},
        ),
        ("vendor.moveit.arm.gripper.close", {}),
        ("vendor.moveit.arm.gripper.open", {}),
        ("vendor.moveit.arm.move_to_named", {"name": HOME_NAME}),
    ]


def _envelope(verb: str, params: dict[str, Any]) -> tuple[str, str]:
    """Build a SPEC-V1 cmd_request. Returns (request_id, json_string)."""
    request_id = str(uuid.uuid4())
    env = {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": ROBOT_ID,
        "request_id": request_id,
        "ts": datetime.now(timezone.utc).isoformat(),
        "params": params,
    }
    return request_id, json.dumps(env)


def main() -> None:
    node = Node()
    steps = _build_sequence()
    idx = -1  # nothing sent yet
    pending_id: str | None = None
    started = False

    def send_step(i: int) -> str:
        verb, params = steps[i]
        rid, payload = _envelope(verb, params)
        node.send_output("cmd_request", pa.array([payload]))
        print(f"[driver] -> step {i}/{len(steps) - 1} {verb} {params} (request_id={rid})",
              flush=True)
        return rid

    for event in node:
        if event["type"] != "INPUT":
            continue
        topic = event["id"]

        # Kick off on the first capabilities advert (the node is up and ready).
        if topic == "capabilities" and not started:
            started = True
            idx = 0
            pending_id = send_step(idx)
            continue

        if topic == "cmd_response":
            try:
                resp = json.loads(event["value"][0].as_py())
            except Exception:  # noqa: BLE001
                continue
            if resp.get("request_id") != pending_id:
                continue  # stale / not ours
            ok = resp.get("ok")
            code = resp.get("code")
            print(f"[driver] <- step {idx} ok={ok} code={code} msg={resp.get('msg', '')}",
                  flush=True)
            idx += 1
            if idx >= len(steps):
                print("[driver] sequence complete.", flush=True)
                pending_id = None
                continue
            pending_id = send_step(idx)


if __name__ == "__main__":
    main()
