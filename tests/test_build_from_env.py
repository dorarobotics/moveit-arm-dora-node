"""build_node_from_env: the arm_api address is checked at startup, and nothing is sent."""
from __future__ import annotations

import socket

import pytest

from moveit_arm_node.runtime import build_node_from_env

_ENV = ("ROBOT_ID", "DORA_MOVEIT_ARM_API", "DORA_MOVEIT_ARM_API_TIMEOUT_S",
        "HEARTBEAT_TIMEOUT_MS", "ARM_API_OPERATOR_PORT")


@pytest.fixture(autouse=True)
def clean_env(monkeypatch: pytest.MonkeyPatch) -> pytest.MonkeyPatch:
    for name in _ENV:
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("ROBOT_ID", "arm-001")
    monkeypatch.setenv("DORA_MOVEIT_ARM_API", "127.0.0.1:19989")
    return monkeypatch


def test_robot_id_required(clean_env):
    clean_env.delenv("ROBOT_ID")
    with pytest.raises(SystemExit, match="ROBOT_ID"):
        build_node_from_env()


def test_operator_port_refused_at_startup(clean_env):
    # Only an address string: build_node_from_env must refuse it before any socket exists.
    clean_env.setenv("DORA_MOVEIT_ARM_API", "127.0.0.1:9988")
    with pytest.raises(SystemExit, match="operator port"):
        build_node_from_env()


def test_operator_port_env_respected(clean_env):
    clean_env.setenv("ARM_API_OPERATOR_PORT", "19988")
    clean_env.setenv("DORA_MOVEIT_ARM_API", "127.0.0.1:19988")
    with pytest.raises(SystemExit, match="operator port"):
        build_node_from_env()


def test_non_loopback_refused(clean_env):
    clean_env.setenv("DORA_MOVEIT_ARM_API", "192.0.2.1:19989")
    with pytest.raises(SystemExit, match="loopback"):
        build_node_from_env()


def test_malformed_address_refused(clean_env):
    clean_env.setenv("DORA_MOVEIT_ARM_API", "nonsense")
    with pytest.raises(SystemExit, match="DORA_MOVEIT_ARM_API"):
        build_node_from_env()


def test_builds_the_node_without_opening_a_socket(clean_env):
    def no_sockets(*_a: object, **_kw: object) -> None:
        raise AssertionError("build_node_from_env opened a socket")

    clean_env.setattr(socket, "socket", no_sockets)
    clean_env.setenv("ARM_API_OPERATOR_PORT", "19988")
    clean_env.setenv("DORA_MOVEIT_ARM_API_TIMEOUT_S", "0.3")
    clean_env.setenv("HEARTBEAT_TIMEOUT_MS", "500")
    node = build_node_from_env()
    assert node.robot_id == "arm-001"
    assert node.heartbeat_timeout_ms == 500
    assert set(node._verbs) == {
        "robot.heartbeat", "robot.estop", "robot.release_control", "robot.get_capabilities",
        "vendor.dora_moveit.arm.state.describe", "vendor.dora_moveit.arm.state.get",
        "vendor.dora_moveit.arm.motion.move_to_named",
        "vendor.dora_moveit.arm.motion.move_to_joint_state",
        "vendor.dora_moveit.arm.motion.move_to_pose",
        "vendor.dora_moveit.arm.motion.move_relative",
        "vendor.dora_moveit.arm.motion.stop",
        "vendor.dora_moveit.arm.gripper.set",
        "vendor.dora_moveit.arm.gripper.open",
        "vendor.dora_moveit.arm.gripper.close",
    }
    client = node._bridge._client
    assert (client.addr, client.timeout_s) == ("127.0.0.1:19989", 0.3)
