"""build_node_from_env: the arm_api address is checked at startup, and nothing is sent."""
from __future__ import annotations

import logging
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


# ---- every setting is checked at startup: a bad value stops the node with a clear message ----


@pytest.mark.parametrize("value", ["-5", "-1", "abc", "1.5", "", "nan", "1e3"])
def test_heartbeat_timeout_must_be_an_integer_of_at_least_zero(clean_env, value):
    clean_env.setenv("HEARTBEAT_TIMEOUT_MS", value)
    with pytest.raises(SystemExit, match="HEARTBEAT_TIMEOUT_MS"):
        build_node_from_env()


def test_heartbeat_timeout_zero_disables_the_deadman_with_a_warning(clean_env, caplog):
    clean_env.setenv("HEARTBEAT_TIMEOUT_MS", "0")
    with caplog.at_level(logging.WARNING, logger="moveit_arm_node.runtime"):
        node = build_node_from_env()
    assert node.heartbeat_timeout_ms == 0
    assert [r.getMessage() for r in caplog.records if r.levelno == logging.WARNING] == [
        "HEARTBEAT_TIMEOUT_MS=0: deadman disabled; simulation only"]


@pytest.mark.parametrize("value", ["nan", "inf", "-inf", "0", "-1", "10.5", "abc", ""])
def test_arm_api_timeout_must_be_finite_and_at_most_10_s(clean_env, value):
    clean_env.setenv("DORA_MOVEIT_ARM_API_TIMEOUT_S", value)
    with pytest.raises(SystemExit, match="DORA_MOVEIT_ARM_API_TIMEOUT_S"):
        build_node_from_env()


@pytest.mark.parametrize("value", ["10", "0.05"])
def test_arm_api_timeout_bounds(clean_env, value):
    clean_env.setenv("DORA_MOVEIT_ARM_API_TIMEOUT_S", value)
    assert build_node_from_env()._bridge._client.timeout_s == float(value)


@pytest.mark.parametrize("value", ["abc", "0", "65536", "-1", "", "19988.0"])
def test_operator_port_must_be_a_port_number(clean_env, value):
    clean_env.setenv("ARM_API_OPERATOR_PORT", value)
    with pytest.raises(SystemExit, match="ARM_API_OPERATOR_PORT"):
        build_node_from_env()


@pytest.mark.parametrize("addr", ["::1:19989", "[::1]:19989", "::ffff:127.0.0.1:19989",
                                  "0.0.0.0:19989", "example.com:19989"])
def test_only_ipv4_loopback_or_localhost(clean_env, addr):
    clean_env.setenv("DORA_MOVEIT_ARM_API", addr)
    with pytest.raises(SystemExit, match="loopback"):
        build_node_from_env()


@pytest.mark.parametrize("addr", ["127.0.0.2:19989", "localhost:19989"])
def test_any_127_address_and_localhost_accepted(clean_env, addr):
    clean_env.setenv("DORA_MOVEIT_ARM_API", addr)
    assert build_node_from_env()._bridge._client.port == 19989
