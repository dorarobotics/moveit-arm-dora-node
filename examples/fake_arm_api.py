#!/usr/bin/env python3
"""Stand-in for dora-moveit's arm_command — a toy arm_api 1.0 server.

It serves 127.0.0.1:${FAKE_ARM_API_PORT:-19989}. Runs ``moveit_arm_node.fake_arm_api``'s ``main`` (a four-joint arm with a gripper) for as long
as the dataflow runs. ``FAKE_ARM_API_OPERATOR_PORT`` is the operator port its capabilities
report; nothing listens there. On a robot this node goes away: arm_command runs in the arm's
own dataflow and moveit_arm reaches its application port instead.
"""
from __future__ import annotations

import os
import threading

from dora import Node

from moveit_arm_node.fake_arm_api import main as serve


def main() -> None:
    argv = [
        "--port", os.environ.get("FAKE_ARM_API_PORT", "19989"),
        "--operator-port", os.environ.get("FAKE_ARM_API_OPERATOR_PORT", "19988"),
    ]
    threading.Thread(target=serve, args=(argv,), name="fake-arm-api", daemon=True).start()
    for event in Node():  # the tick input keeps the event stream open until STOP
        if event["type"] == "STOP":
            break


if __name__ == "__main__":
    main()
