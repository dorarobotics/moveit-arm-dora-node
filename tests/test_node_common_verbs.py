"""The four SPEC-V1 common verbs, over a FakeArmBridge."""
from __future__ import annotations

import time

from moveit_arm_node.arm_bridge import ArmReply
from moveit_arm_node.declarations import arm_declaration, capabilities_advert
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_status

ROBOT_VERBS = ["robot.estop", "robot.get_capabilities", "robot.heartbeat",
               "robot.release_control"]
NOT_CONFIRMED = "estop latched in the node, but the arm did not confirm its e-stop"


def _node(heartbeat_timeout_ms: int = 1000) -> tuple[MoveItArmNode, FakeArmBridge]:
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id="arm-test", heartbeat_timeout_ms=heartbeat_timeout_ms,
                      arm_bridge=b)
    n.install_common_verbs()
    return n, b


def test_heartbeat_ok():
    n, b = _node()
    assert n.dispatch("robot.heartbeat", {}) == {"ok": True, "code": "0"}
    assert b.sent == []


def test_heartbeat_when_watchdog_disabled_still_ok():
    n, _ = _node(heartbeat_timeout_ms=0)
    assert n.dispatch("robot.heartbeat", {})["ok"] is True


def test_estop_estops_the_arm():
    n, b = _node()
    out = n.dispatch("robot.estop", {"reason": "x"})
    assert out == {"ok": True, "code": "0"}
    assert ("estop", {"reason": "x"}) in b.sent
    assert (n.is_estopped, n.estop_reason) == (True, "x")
    assert n.drain_safety_events() == [
        {"kind": "estop", "robot_id": "arm-test", "reason": "x", "seq": 1}
    ]


def test_estop_reports_when_the_arm_does_not_confirm():
    n, b = _node()
    b.reply = ArmReply.unreachable("no reply from arm_api")
    out = n.dispatch("robot.estop", {"reason": "x"})
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["msg"].startswith(NOT_CONFIRMED)
    assert out["data"] == {"arm_api_result": "unreachable",
                           "arm_api_reason": "no reply from arm_api"}
    assert (n.is_estopped, n.estop_reason) == (True, "x")  # latched all the same
    assert [e["kind"] for e in n.drain_safety_events()] == ["estop"]


def test_estop_reason_defaults_to_unspecified():
    n, b = _node()
    assert n.dispatch("robot.estop", {})["ok"] is True
    assert n.estop_reason == "unspecified"
    assert b.sent == [("estop", {"reason": "unspecified"})]


def test_estop_sends_at_most_64_characters_of_reason_to_the_arm():
    n, b = _node()
    long = "r" * 100
    n.dispatch("robot.estop", {"reason": long})
    assert b.sent == [("estop", {"reason": long[:64]})]
    assert n.estop_reason == long


def test_estop_with_a_reason_that_is_not_text_still_estops_the_arm():
    n, b = _node()
    assert n.dispatch("robot.estop", {"reason": 5})["ok"] is True
    assert b.sent == [("estop", {"reason": "5"})]
    assert (n.is_estopped, n.estop_reason) == (True, "5")


def test_estop_with_a_null_reason_is_unspecified():
    n, b = _node()
    assert n.dispatch("robot.estop", {"reason": None})["ok"] is True
    assert b.sent == [("estop", {"reason": "unspecified"})]


def test_estop_ignores_unknown_params():
    n, b = _node()
    out = n.dispatch("robot.estop", {"reason": "x", "extra": 1})
    assert out == {"ok": True, "code": "0"}
    assert b.sent == [("estop", {"reason": "x"})]
    assert (n.is_estopped, n.estop_reason) == (True, "x")
    assert [e["kind"] for e in n.drain_safety_events()] == ["estop"]
    for params in ({"extra": 1, "control_source": "c"}, {"self": 1}):
        n2, b2 = _node()
        assert n2.dispatch("robot.estop", params)["ok"] is True, params
        assert b2.sent == [("estop", {"reason": "unspecified"})] and n2.is_estopped is True


def test_estop_with_an_empty_reason_is_unspecified():
    n, b = _node()
    assert n.dispatch("robot.estop", {"reason": ""})["ok"] is True
    assert b.sent == [("estop", {"reason": "unspecified"})]
    assert (n.is_estopped, n.estop_reason) == (True, "unspecified")
    assert n.drain_safety_events()[0]["reason"] == "unspecified"


def test_other_verbs_still_refuse_unknown_params():
    n, _ = _node()
    out = n.dispatch("robot.release_control", {"control_source": "a", "extra": 1})
    assert (out["ok"], out["code"]) == (False, "INVALID_PARAMS")


def test_estop_without_a_bridge_latches_the_node():
    n = MoveItArmNode(robot_id="arm-test")
    n.install_common_verbs()
    assert n.dispatch("robot.estop", {"reason": "x"}) == {"ok": True, "code": "0"}
    assert n.is_estopped is True


def test_estop_latch_lasts():
    n, _ = _node()
    n.dispatch("robot.estop", {"reason": "x"})
    n.dispatch("robot.heartbeat", {})
    n.dispatch("robot.release_control", {"control_source": "a"})
    assert (n.is_estopped, n.estop_reason) == (True, "x")


def test_release_control_frees_the_slot_and_never_sends_release():
    n, b = _node()
    n._guard.acquire("caller-a")
    n._watchdog.arm()
    out = n.dispatch("robot.release_control", {"control_source": "caller-a"})
    assert out == {"ok": True, "code": "0"}
    assert n._guard.holder is None
    assert n._watchdog._armed is False
    assert b.sent == []


def test_release_control_by_non_holder_is_ok_but_noop():
    n, b = _node()
    n._guard.acquire("caller-a")
    n._watchdog.arm()
    out = n.dispatch("robot.release_control", {"control_source": "stranger"})
    assert out["ok"] is True  # idempotent; never an error
    assert n._guard.holder == "caller-a"
    assert n._watchdog._armed is True  # the holder is still watched
    assert b.sent == []


def test_get_capabilities_is_the_generated_advert():
    n, b = _node()
    n.install_state_verbs()
    before = n.dispatch("robot.get_capabilities", {})
    assert before["ok"] is True
    assert before["data"] == n.capabilities_advert()
    assert [c["verb"] for c in before["data"]["commands"]] == ROBOT_VERBS
    assert before["data"]["arm"] is None
    b.set_view(arm_status())
    caps = b.view().capabilities
    after = n.dispatch("robot.get_capabilities", {})["data"]
    assert after == capabilities_advert("arm-test", 1000, caps, n._verbs)
    assert after["arm"] == arm_declaration(caps)
    assert [c["verb"] for c in after["commands"]] == ROBOT_VERBS + [
        "vendor.dora_moveit.arm.state.describe", "vendor.dora_moveit.arm.state.get"]
    assert after["safety"] == {"heartbeat_timeout_ms": 1000}


def test_dispatch_bad_args_returns_invalid_params():
    n, _ = _node()
    out = n.dispatch("robot.heartbeat", {"bogus": 1})
    assert (out["ok"], out["code"]) == (False, "INVALID_PARAMS")
    assert "robot.heartbeat" in out["msg"]


def test_heartbeat_timeout_latches_the_node():
    n, _ = _node(heartbeat_timeout_ms=1)
    n._watchdog.arm()
    deadline = time.monotonic() + 2.0
    while not n.is_estopped and time.monotonic() < deadline:
        n.tick_watchdog()
    assert (n.is_estopped, n.estop_reason) == (True, "heartbeat_timeout")
    assert n.drain_safety_events() == [
        {"kind": "heartbeat_timeout", "robot_id": "arm-test", "stop": "ok", "seq": 1}
    ]
