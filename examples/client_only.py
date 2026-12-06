#!/usr/bin/env python3
"""Mode C — Python without dora: arm_api through ArmApiClient, and the typed state.

Starts the toy arm_api server (moveit_arm_node.fake_arm_api) on a free loopback port, so it
runs anywhere. On a robot, leave the toy server out and set ``ArmConfig.arm_api`` to
arm_command's application port.
"""
from __future__ import annotations

import time

from moveit_arm_node.arm_api import TERMINAL_STATES, ArmApiClient
from moveit_arm_node.arm_bridge import DoraMoveitArmBridge
from moveit_arm_node.client import ArmConfig, MoveItArmClient
from moveit_arm_node.client.state import RobotState
from moveit_arm_node.fake_arm_api import FakeArmApi
from moveit_arm_node.node import MoveItArmNode


def main() -> None:
    with FakeArmApi(port=0) as fake:  # port 0: a free port
        client = MoveItArmClient(config=ArmConfig(robot_id="arm-demo", arm_api=fake.addr))
        api = ArmApiClient(client.config.arm_api)

        caps = api.capabilities()
        chain = caps["chains"][0]
        print(f"arm {caps['robot']}: joints {[j['name'] for j in chain['joints']]}, "
              f"named poses {chain['named_poses']}")

        ack = api.move_named("ready")
        if not ack["ok"]:
            raise SystemExit(f"move_named refused: {ack['result']} {ack['reason']}")
        record = api.motion(ack["motion_id"])["motion"]
        deadline = time.monotonic() + 10.0
        while record["state"] not in TERMINAL_STATES and time.monotonic() < deadline:
            time.sleep(0.1)
            record = api.motion(ack["motion_id"])["motion"]
        print(f"move_named ready: motion {record['state']}")

        # What moveit_arm's `state` stream carries, read back as a typed RobotState.
        node = MoveItArmNode(robot_id=client.config.robot_id,
                             arm_bridge=DoraMoveitArmBridge(api))
        node.poll_arm()
        state = RobotState.from_snapshot(node.state_snapshot())
        print(f"state: joints={state.joint_positions} gripper={state.gripper} "
              f"estopped={state.estopped}")


if __name__ == "__main__":
    main()
