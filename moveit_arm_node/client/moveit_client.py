"""MoveItArmClient — typed Mode C surface. Currently a thin holder for the config.

The typed state of the ``state`` stream is ``moveit_arm_node.client.state.RobotState``. To drive
the arm from Python without dora, talk to dora-moveit directly with
``moveit_arm_node.arm_api.ArmApiClient`` (its arm command interface arm_api 1.0, loopback UDP on
the robot): capabilities, status, the motion and gripper commands, motion records, stop and
estop. It never sends ``release``: a latched e-stop is released by a person at the robot.
"""
from __future__ import annotations

from dataclasses import dataclass

from moveit_arm_node.arm_api import DEFAULT_ADDR


@dataclass(frozen=True)
class ArmConfig:
    robot_id: str
    arm_api: str = DEFAULT_ADDR  # arm_command's application port, as DORA_MOVEIT_ARM_API


class MoveItArmClient:
    """Holds an :class:`ArmConfig`; it sends nothing.

    To command the arm, use ``moveit_arm_node.arm_api.ArmApiClient(config.arm_api)``.
    """

    def __init__(self, *, config: ArmConfig) -> None:
        self.config = config
