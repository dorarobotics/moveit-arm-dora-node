"""Lifecycle invariants: clean construction, registration, the node's latch."""
from __future__ import annotations

import pytest

from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_status


def test_node_starts_with_no_verbs():
    n = MoveItArmNode(robot_id="arm-test")
    assert n.dispatch("robot.heartbeat", {}) == {
        "ok": False, "code": "INVALID_PARAMS", "msg": "unknown verb: robot.heartbeat",
    }


def test_install_common_verbs_twice_raises():
    n = MoveItArmNode(robot_id="arm-test")
    n.install_common_verbs()
    with pytest.raises(ValueError, match="already registered"):
        n.install_common_verbs()


def test_state_verbs_need_a_bridge():
    n = MoveItArmNode(robot_id="arm-test")
    with pytest.raises(ValueError, match="arm_bridge"):
        n.install_state_verbs()


def test_full_install_sequence():
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id="arm-test", arm_bridge=b)
    n.install_common_verbs()
    n.install_state_verbs()
    b.set_view(arm_status())
    verbs = {c["verb"] for c in n.dispatch("robot.get_capabilities", {})["data"]["commands"]}
    assert verbs == {
        "robot.heartbeat", "robot.estop", "robot.release_control", "robot.get_capabilities",
        "vendor.dora_moveit.arm.state.describe", "vendor.dora_moveit.arm.state.get",
    }
    assert not [v for v in verbs if v.startswith("vendor.moveit.")]  # no 0.1.0 names


def test_no_verb_clears_the_latch():
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id="arm-test", arm_bridge=b)
    n.install_common_verbs()
    n.install_state_verbs()
    b.set_view(arm_status())
    n.dispatch("robot.estop", {"reason": "x"})
    for verb in set(n._verbs) - {"robot.estop"}:
        n.dispatch(verb, {"control_source": "a"} if verb == "robot.release_control" else {})
    assert (n.is_estopped, n.estop_reason) == (True, "x")
    assert b.sent == [("estop", {"reason": "x"})]  # and nothing that would release it
