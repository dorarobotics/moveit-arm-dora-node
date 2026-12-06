#!/usr/bin/env python3
"""Stand-in for dora-moveit's arm_command — a toy arm_api 1.0 server.

It serves 127.0.0.1:${FAKE_ARM_API_PORT:-19989} (``moveit_arm_node.fake_arm_api``: a four-joint
arm with a gripper) for as long as the dataflow runs. ``FAKE_ARM_API_OPERATOR_PORT`` is the
operator port its capabilities report; nothing listens there.

The port is bound before this node joins the dataflow: when something else already holds it,
the node exits with an error, so the demo never drives whatever is listening there. On a robot
this node goes away: arm_command runs in the arm's own dataflow and moveit_arm reaches its
application port instead.
"""
from __future__ import annotations

import os

from moveit_arm_node.fake_arm_api import FakeArmApi


def start_fake() -> FakeArmApi:
    """Bind and start the toy server; SystemExit when the port is taken. Needs no dora."""
    port = int(os.environ.get("FAKE_ARM_API_PORT", "19989"))
    operator_port = int(os.environ.get("FAKE_ARM_API_OPERATOR_PORT", "19988"))
    try:
        fake = FakeArmApi("127.0.0.1", port, operator_port=operator_port)
    except OSError as exc:
        raise SystemExit(f"fake arm_api: cannot bind 127.0.0.1:{port}: {exc}") from None
    return fake.start()


def main() -> None:
    fake = start_fake()  # first: a taken port ends this node before it joins the dataflow
    print(f"fake arm_api on {fake.addr}", flush=True)
    from dora import Node  # only once the port is ours

    try:
        for event in Node():  # the tick input keeps the event stream open until STOP
            if event["type"] == "STOP":
                break
    finally:
        fake.stop()


if __name__ == "__main__":
    main()
