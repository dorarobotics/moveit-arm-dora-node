"""Opt-in smoke test: the node's runtime against a running ref_sim / ref_fake dataflow.

Skipped unless ``MOVEIT_ARM_SMOKE_API`` (host:port of arm_command's application port) is set.
``MOVEIT_ARM_SMOKE_OPERATOR`` (the operator port) lets the test play the person at the robot
with a raw ``release`` datagram; the node never sends one. See the README, "Smoke test".

It moves an arm and releases its e-stop, so it guards what it talks to: it is skipped when
either setting names one of arm_api's default ports (9988, 9989), where a real arm may answer,
and it fails before any motion unless the arm it reaches is dora-moveit's ``ref_arm``.
"""
from __future__ import annotations

import json
import os
import socket
import time
from collections.abc import Callable, Iterator
from typing import Any

import pytest

from moveit_arm_node.arm_api import ArmApiClient
from moveit_arm_node.arm_bridge import DoraMoveitArmBridge
from moveit_arm_node.node import MoveItArmNode
from moveit_arm_node.runtime import MoveItArmRuntime
from tests.test_runtime import (
    GRIPPER_CLOSE,
    NAMED,
    RELATIVE,
    RID,
    FakeDoraNode,
    _cmd_request,
)

API = os.environ.get("MOVEIT_ARM_SMOKE_API", "")
OPERATOR = os.environ.get("MOVEIT_ARM_SMOKE_OPERATOR", "")
MIN_MOVE_RAD = 0.1  # a pose closer than this is not a motion the deadman can interrupt
DEFAULT_PORTS = (9988, 9989)  # arm_api's own operator and application ports
SMOKE_ROBOT = "ref_arm"  # the only arm this test moves


def default_port_refusal(api: str, operator: str) -> str | None:
    """Why the smoke test must not run with these settings, or None: a port of arm_api's
    defaults may be a real arm's. Decided from the text alone; nothing is sent."""
    ports = (("MOVEIT_ARM_SMOKE_API", api.strip().rpartition(":")[2]),
             ("MOVEIT_ARM_SMOKE_OPERATOR", operator.strip()))
    for name, port in ports:
        if port.isdigit() and int(port) in DEFAULT_PORTS:
            return (f"{name} names port {int(port)}, one of arm_api's default ports, where a real "
                    "arm may answer; run the smoke flow on other ports (19988 and 19989)")
    return None


_REFUSAL = default_port_refusal(API, OPERATOR)

pytestmark = [
    pytest.mark.skipif(not API, reason="MOVEIT_ARM_SMOKE_API is not set"),
    pytest.mark.skipif(_REFUSAL is not None, reason=_REFUSAL or ""),
]


def _wait(cond: Callable[[], bool], timeout_s: float, step_s: float = 0.1) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(step_s)
    return cond()


def _release_at_the_robot() -> dict[str, Any]:
    """What the person at the robot does: a raw ``release`` to the operator port."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(2.0)
        s.sendto(json.dumps({"cmd": "release", "id": "smoke-release"}).encode(),
                 ("127.0.0.1", int(OPERATOR)))
        reply: dict[str, Any] = json.loads(s.recv(65536))
        return reply


def _make(heartbeat_timeout_ms: int = 1000) -> tuple[MoveItArmRuntime, MoveItArmNode]:
    bridge = DoraMoveitArmBridge(ArmApiClient(API, timeout_s=1.0))
    node = MoveItArmNode(robot_id=RID, heartbeat_timeout_ms=heartbeat_timeout_ms,
                         arm_bridge=bridge)
    node.install_common_verbs()
    node.install_state_verbs()
    node.install_motion_verbs()
    node.install_gripper_verbs()
    return MoveItArmRuntime(node), node


class Rig:
    def __init__(self, heartbeat_timeout_ms: int = 1000) -> None:
        self.rt, self.node = _make(heartbeat_timeout_ms)
        self.out = FakeDoraNode()
        self._n = 0

    def pump(self) -> None:
        self.rt.poll_arm_once(self.out)
        self.rt.tick_watchdog_once(self.out)

    def send(self, verb: str, params: dict[str, Any] | None = None) -> str:
        self._n += 1
        rid = f"s{self._n}"
        self.rt.on_event(_cmd_request(verb, params or {}, request_id=rid), self.out)
        return rid

    def reply(self, rid: str) -> dict[str, Any] | None:
        for r in self.out.by_id("cmd_response"):
            if r["request_id"] == rid:
                return r  # type: ignore[no-any-return]
        return None

    def call(self, verb: str, params: dict[str, Any] | None = None, timeout_s: float = 40.0,
             heartbeats: bool = True) -> dict[str, Any]:
        """Send a request and pump until it is answered (the deadman is fed meanwhile)."""
        rid = self.send(verb, params)
        last = 0.0

        def answered() -> bool:
            nonlocal last
            if heartbeats and time.monotonic() - last > 0.1:
                self.rt.on_event(_cmd_request("robot.heartbeat", {}, request_id="hb"), self.out)
                last = time.monotonic()
            self.pump()
            return self.reply(rid) is not None

        assert _wait(answered, timeout_s, 0.05), f"{verb} was not answered in {timeout_s:g} s"
        reply = self.reply(rid)
        assert reply is not None
        return reply

    def connect(self, timeout_s: float = 120.0) -> None:
        """Wait for arm_api, and fail before any motion unless it serves ``ref_arm``."""
        assert _wait(lambda: (self.pump(), self.node._view().connected)[1], timeout_s, 0.5), (
            f"no arm_api on {API} within {timeout_s:g} s: is the flow running?")
        robot = (self.node._view().capabilities or {}).get("robot")
        if robot != SMOKE_ROBOT:
            pytest.fail(f"arm_api on {API} serves {robot!r}, not {SMOKE_ROBOT!r}: the smoke test "
                        "moves only dora-moveit's reference arm, so it sends nothing more",
                        pytrace=False)


@pytest.fixture
def rig() -> Iterator[Rig]:
    r = Rig()
    r.connect()
    yield r


def _gate_latched(r: Rig) -> bool:
    r.pump()
    return (r.node._view().part("gate") or {}).get("latched") is True


def test_connects_and_advertises(rig: Rig) -> None:
    caps = rig.node._view().capabilities
    assert caps is not None and caps["robot"] == "ref_arm"
    assert rig.node._view().connected


def _farthest_pose(rig: Rig) -> tuple[str, float]:
    """The named pose farthest from the arm's current joints, and how far (rad): dry runs,
    whose plans say how far each pose is from here."""
    caps = rig.node._view().capabilities
    assert caps is not None
    best_name, best = "", -1.0
    for name in caps["chains"][0]["named_poses"]:
        resp = rig.call(NAMED, {"name": name, "dry_run": True}, 20.0)
        assert resp["ok"] is True, resp
        change = float(resp["data"]["motion"]["plan"]["max_joint_change_rad"])
        if change > best:
            best_name, best = name, change
    return best_name, best


def test_named_move_succeeds(rig: Rig) -> None:
    farthest, _ = _farthest_pose(rig)
    resp = rig.call(NAMED, {"name": farthest}, 40.0)
    assert resp["ok"] is True, resp
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"
    assert resp["data"]["motion"]["executed"] is True


# The test pins its start pose: the reference arm has 4 joints and a relative move holds the tool
# orientation, so a small straight move plans only from some poses and in some directions.
def test_dry_run_relative_does_not_move(rig: Rig) -> None:
    moved = rig.call(NAMED, {"name": "home"}, 40.0)
    assert moved["ok"] is True, moved
    resp = rig.call(RELATIVE, {"dz": -0.02, "dry_run": True}, 20.0)
    assert resp["ok"] is True, resp
    assert resp["data"]["motion"]["executed"] is False
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"


def test_deadman_stops_a_move() -> None:
    r = Rig(heartbeat_timeout_ms=300)
    r.connect()
    target, distance = _farthest_pose(r)  # independent of where an earlier test left the arm
    if distance < MIN_MOVE_RAD:
        pytest.skip(f"every named pose is within {MIN_MOVE_RAD} rad of the arm: no real motion to stop")
    rid = r.send(NAMED, {"name": target, "control_source": "smoke"})
    assert _wait(lambda: (r.pump(), r.reply(rid) is not None)[1], 40.0, 0.05)
    resp = r.reply(rid)
    assert resp is not None
    assert resp["ok"] is False, "the move finished before the deadman fired"
    assert resp["data"]["motion"]["state"] == "CANCELED"
    assert "heartbeat_timeout" in resp["msg"]


@pytest.mark.skipif(not OPERATOR, reason="MOVEIT_ARM_SMOKE_OPERATOR is not set")
def test_estop_then_operator_release(rig: Rig) -> None:
    try:
        assert rig.call("robot.estop", {"reason": "smoke"})["ok"] is True
        assert _wait(lambda: _gate_latched(rig), 10.0)
    finally:  # always clear the latch, so a failed assertion leaves the flow usable
        released = _release_at_the_robot()
    assert released.get("ok") is True
    assert _wait(lambda: not _gate_latched(rig) and (rig.node._view().part("gate") or {}).get(
        "latched") is False, 10.0)
    out = FakeDoraNode()
    rig.rt.publish_state_once(out)
    assert out.by_id("state")[-1]["estopped"] is True  # the node stays latched until restart


def test_gripper_on_ref_fake(rig: Rig) -> None:
    caps = rig.node._view().capabilities
    assert caps is not None
    if "gripper" not in caps["resources"]:
        pytest.skip("this arm has no gripper (ref_sim); run against ref_fake")
    resp = rig.call(GRIPPER_CLOSE, {}, 20.0)
    assert resp["ok"] is True, resp
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"
