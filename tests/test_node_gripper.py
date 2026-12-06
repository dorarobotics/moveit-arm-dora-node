"""Gripper verbs over a FakeArmBridge: position 0..1 (width in metres is gone), deferred outcome."""
from __future__ import annotations

from typing import Any

from moveit_arm_node.declarations import TIERS
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_capabilities, arm_status

P = "vendor.dora_moveit.arm."
SET = P + "gripper.set"
OPEN = P + "gripper.open"
CLOSE = P + "gripper.close"
MOTION_VERBS = [P + "motion." + v for v in
                ("move_relative", "move_to_joint_state", "move_to_named", "move_to_pose", "stop")]


def _node() -> tuple[MoveItArmNode, FakeArmBridge]:
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id="arm-test", arm_bridge=b)
    n.install_common_verbs()
    n.install_motion_verbs()
    n.install_gripper_verbs()
    b.set_view(arm_status())
    return n, b


def _start(n: MoveItArmNode, verb: str, params: dict[str, Any]) -> str:
    out = n.dispatch(verb, params)
    assert out["code"] == "DEFERRED", out
    return str(out["data"]["motion_id"])


def test_gripper_set_position_and_effort():
    n, b = _node()
    mid = _start(n, SET, {"position": 0.5, "effort": 0.3, "control_source": "a"})
    assert b.sent == [("gripper", {"position": 0.5, "effort": 0.3, "motion_id": mid})]
    assert n._guard.holder == "a"
    for verb, params, sent in ((SET, {"position": 1}, ("gripper", {"position": 1.0})),
                               (OPEN, {}, ("gripper_open", {})),
                               (CLOSE, {"effort": 0.8}, ("gripper_close", {"effort": 0.8}))):
        n, b = _node()
        mid = _start(n, verb, params)
        assert b.sent == [(sent[0], {**sent[1], "motion_id": mid})], verb
    n, b = _node()
    for verb, params in ((SET, {}), (SET, {"position": -0.1}), (SET, {"position": 1.5}),
                         (SET, {"position": 0.5, "effort": 2}), (CLOSE, {"effort": -1})):
        out = n.dispatch(verb, params)
        assert (out["ok"], out["code"]) == (False, "INVALID_PARAMS"), params
    assert b.sent == []


def test_gripper_width_is_gone():
    n, b = _node()
    for params in ({"width": 0.04}, {"width": 0.04, "position": 0.5}):
        out = n.dispatch(SET, params)
        assert (out["ok"], out["code"]) == (False, "INVALID_PARAMS"), params
        assert "position 0..1" in out["msg"]
    assert b.sent == []


def test_gripper_verbs_not_advertised_without_gripper():
    n, b = _node()
    b.set_view(arm_status(gripper=False), arm_capabilities(gripper=False))
    commands = n.capabilities_advert()["commands"]
    verbs = [c["verb"] for c in commands]
    assert not [v for v in verbs if ".gripper." in v]
    assert set(MOTION_VERBS) <= set(verbs)
    assert all(c["safety_tier"] == TIERS[c["verb"]] for c in commands)
    assert TIERS[P + "motion.move_to_named"] == "safe_motion"
    b.set_view(arm_status(), arm_capabilities())
    verbs = [c["verb"] for c in n.capabilities_advert()["commands"]]
    assert {SET, OPEN, CLOSE} <= set(verbs)


def test_gripper_outcome_is_reached_or_blocked():
    for result in ("reached", "blocked"):
        n, b = _node()
        gid = _start(n, CLOSE, {})
        assert n.motion_outcome(gid) is None
        b.finish(gid, "SUCCEEDED", result=result)
        out = n.motion_outcome(gid)
        assert (out["ok"], out["code"]) == (True, "0")
        assert out["data"]["motion"]["result"] == result
    n, b = _node()
    gid = _start(n, OPEN, {})
    b.finish(gid, "ABORTED", "refused:estop_latched")
    out = n.motion_outcome(gid)
    assert (out["ok"], out["msg"]) == (False, "motion aborted: refused:estop_latched")
