"""Motion verbs over a FakeArmBridge: params, refusals, the node's slots and the motion's outcome."""
from __future__ import annotations

import logging
import time
from typing import Any
from unittest.mock import ANY

import pytest

from moveit_arm_node.arm_api import ArmApiClient
from moveit_arm_node.arm_bridge import ArmReply, DoraMoveitArmBridge
from moveit_arm_node.fake_arm_api import FakeArmApi
from moveit_arm_node.node import MoveItArmNode, outcome, refusal, relative_delta
from tests.fakes import FakeArmBridge, arm_capabilities, arm_status, closed_udp_port

P = "vendor.dora_moveit.arm."
NAMED = P + "motion.move_to_named"
JOINTS = P + "motion.move_to_joint_state"
POSE = P + "motion.move_to_pose"
RELATIVE = P + "motion.move_relative"
STOP = P + "motion.stop"
GRIPPER_SET = P + "gripper.set"
GRIPPER_OPEN = P + "gripper.open"
GRIPPER_CLOSE = P + "gripper.close"


def _install(n: MoveItArmNode) -> MoveItArmNode:
    n.install_common_verbs()
    n.install_state_verbs()
    n.install_motion_verbs()
    n.install_gripper_verbs()
    return n


def _node() -> tuple[MoveItArmNode, FakeArmBridge]:
    b = FakeArmBridge()
    n = _install(MoveItArmNode(robot_id="arm-test", arm_bridge=b))
    b.set_view(arm_status())
    return n, b


def _start(n: MoveItArmNode, verb: str = NAMED, params: dict[str, Any] | None = None) -> str:
    out = n.dispatch(verb, {"name": "ready"} if params is None else params)
    assert out["code"] == "DEFERRED", out
    return str(out["data"]["motion_id"])


def _invalid(out: dict[str, Any]) -> bool:
    return (out["ok"], out["code"]) == (False, "INVALID_PARAMS")


def test_move_to_named_defers_and_sends_move_named():
    n, b = _node()
    out = n.dispatch(NAMED, {"name": "home", "control_source": "agent"})
    assert out == {"code": "DEFERRED", "data": {"motion_id": ANY}}
    mid = out["data"]["motion_id"]
    assert mid.startswith("ma") and len(mid) == 18
    assert b.sent == [("move_named", {"name": "home", "motion_id": mid})]
    assert n._guard.holder == "agent"
    assert n.motion_outcome(mid) is None  # still running
    assert n._guard.holder == "agent"


def test_joint_state_list_or_dict():
    n, b = _node()
    mid = _start(n, JOINTS, {"joints": [0.1, 0.2, -0.3, 0]})
    assert b.sent == [("move_joints", {"positions": [0.1, 0.2, -0.3, 0.0], "motion_id": mid})]
    n, b = _node()
    mid = _start(n, JOINTS, {"joints": {"j1": 0.1, "j2": 0, "j3": 0.0, "j4": -1.0}})
    assert b.sent == [("move_joints", {"joints": {"j1": 0.1, "j2": 0.0, "j3": 0.0, "j4": -1.0},
                                       "motion_id": mid})]
    n, b = _node()
    for joints in ([], {}, None, 0.5, "0,0,0,0"):
        assert _invalid(n.dispatch(JOINTS, {"joints": joints})), joints
    assert b.sent == []


def test_move_to_pose_pose_or_flat():
    p, q = [0.3, 0.0, 0.4], [0.0, 0.0, 0.0, 1.0]
    for params, fields in (
        ({"pose": {"position": p, "orientation": q}}, {"position": p, "orientation": q}),
        ({"pose": {"position": p}}, {"position": p}),
        ({"position": p, "orientation": q}, {"position": p, "orientation": q}),
        ({"position": p}, {"position": p}),
    ):
        n, b = _node()
        mid = _start(n, POSE, params)
        assert b.sent == [("move_pose", {**fields, "motion_id": mid})], params
    n, b = _node()
    for params in (
        {"pose": {"position": p}, "position": p},  # both shapes
        {"pose": {"position": p}, "orientation": q},
        {"orientation": q},  # no position
        {"pose": {"orientation": q}},
        {},
        {"pose": {"position": p, "frame": "base"}},
        {"pose": [0.3, 0.0, 0.4]},
        {"position": [0.3, 0.0]},
        {"position": p, "orientation": [0.0, 0.0, 1.0]},
    ):
        assert _invalid(n.dispatch(POSE, params)), params
    assert b.sent == []


@pytest.mark.parametrize("direction,delta", [
    ("left", (0.0, 0.05, 0.0)), ("right", (0.0, -0.05, 0.0)), ("up", (0.0, 0.0, 0.05)),
    ("down", (0.0, 0.0, -0.05)), ("forward", (0.05, 0.0, 0.0)), ("back", (-0.05, 0.0, 0.0)),
])
def test_relative_delta_directions(direction, delta):
    assert relative_delta(None, None, None, direction, 0.05) == delta


def test_relative_delta_components_default_to_zero():
    assert relative_delta(0.01, None, None, None, None) == (0.01, 0.0, 0.0)
    assert relative_delta(None, None, None, None, None) == (0.0, 0.0, 0.0)
    for args in ((None, None, None, "sideways", 0.05), (0.01, None, None, "left", 0.05),
                 (None, None, None, "left", None), (None, None, None, None, 0.05),
                 (None, None, None, "up", -0.05)):
        with pytest.raises(ValueError):
            relative_delta(*args)


def test_move_relative_direction_sugar():
    n, b = _node()
    mid = _start(n, RELATIVE, {"direction": "left", "distance": 0.05})
    assert b.sent == [("move_relative", {"dx": 0.0, "dy": 0.05, "dz": 0.0, "motion_id": mid})]
    n, b = _node()
    mid = _start(n, RELATIVE, {"dz": -0.02})
    assert b.sent == [("move_relative", {"dx": 0.0, "dy": 0.0, "dz": -0.02, "motion_id": mid})]
    n, b = _node()
    for params in ({"direction": "sideways", "distance": 0.05},
                   {"direction": "left", "distance": 0.05, "dx": 0.01},
                   {"direction": "left"}, {"distance": 0.05}):
        assert _invalid(n.dispatch(RELATIVE, params)), params
    assert b.sent == []


def test_dry_run_sends_plan_only():
    for verb, params in ((NAMED, {"name": "ready"}), (JOINTS, {"joints": [0.0, 0.0, 0.0, 0.0]}),
                         (POSE, {"position": [0.3, 0.0, 0.4]}), (RELATIVE, {"dz": 0.01})):
        n, b = _node()
        _start(n, verb, {**params, "dry_run": True})
        assert b.sent[-1][1]["plan_only"] is True, verb
        n, b = _node()
        _start(n, verb, {**params, "dry_run": False})
        assert "plan_only" not in b.sent[-1][1], verb
    n, b = _node()
    assert _invalid(n.dispatch(NAMED, {"name": "ready", "dry_run": "yes"}))
    assert _invalid(n.dispatch(GRIPPER_OPEN, {"dry_run": True}))  # a gripper motion is not planned
    assert b.sent == []


WRONG_TYPED = [
    (RELATIVE, {"dx": True}),
    (RELATIVE, {"dx": "0.1"}),
    (RELATIVE, {"dy": float("nan")}),
    (RELATIVE, {"dz": float("inf")}),
    (RELATIVE, {"dx": 10**400}),
    (RELATIVE, {"direction": "up", "distance": "0.05"}),
    (RELATIVE, {"direction": "up", "distance": True}),
    (RELATIVE, {"direction": 1, "distance": 0.05}),
    (JOINTS, {"joints": [[1]]}),
    (JOINTS, {"joints": [0.1, "0.2", 0.0, 0.0]}),
    (JOINTS, {"joints": [0.1, True, 0.0, 0.0]}),
    (JOINTS, {"joints": [0.1, float("nan"), 0.0, 0.0]}),
    (JOINTS, {"joints": {"j1": "1"}}),
    (JOINTS, {"joints": {"j1": [1.0]}}),
    (JOINTS, {"joints": {"j1": float("-inf")}}),
    (POSE, {"position": [0.3, 0.0, float("nan")]}),
    (POSE, {"position": [0.3, 0.0, True]}),
    (POSE, {"position": "0.3,0,0.4"}),
    (POSE, {"position": [0.3, 0.0, 0.4], "orientation": [0, 0, 0, "1"]}),
    (NAMED, {"name": 5}),
    (NAMED, {"name": ""}),
    (NAMED, {}),
    (NAMED, {"name": "ready", "dry_run": 1}),
    (NAMED, {"name": "ready", "control_source": 5}),
    (NAMED, {"name": "ready", "speed": 0.5}),
    (GRIPPER_SET, {"position": True}),
    (GRIPPER_SET, {"position": "0.5"}),
    (GRIPPER_SET, {"position": 0.5, "effort": float("nan")}),
    (GRIPPER_CLOSE, {"effort": "1"}),
]


@pytest.mark.parametrize("verb,params", WRONG_TYPED)
def test_wrong_typed_params_are_invalid_and_nothing_is_sent(verb, params):
    n, b = _node()
    assert _invalid(n.dispatch(verb, params))
    assert b.sent == []
    assert n._guard.holder is None


@pytest.mark.parametrize("result,reason,code", [
    ("busy", "", "CONTROLLER_BUSY"),
    ("refused", "unknown_name", "INVALID_PARAMS"),
    ("refused", "limits", "INVALID_PARAMS"),
    ("refused", "bad_params", "INVALID_PARAMS"),
    ("refused", "step_too_long", "INVALID_PARAMS"),
    ("refused", "multi_chain", "INVALID_PARAMS"),
    ("refused", "no_end_effector", "INVALID_PARAMS"),
    ("bad_request", "x", "INVALID_PARAMS"),
    ("refused", "duplicate_motion_id", "VENDOR_ERROR"),
    ("not_allowed", "x", "VENDOR_ERROR"),
    ("estop_active", "", "VENDOR_ERROR"),
    ("gate_unknown", "", "VENDOR_ERROR"),
    ("unreachable", "x", "VENDOR_ERROR"),
    ("refused_port", "x", "VENDOR_ERROR"),
    ("unsupported", "x", "VENDOR_ERROR"),
])
def test_refusals_map_to_spec_codes(result, reason, code):
    n, b = _node()
    b.move_reply = ArmReply(ok=False, result=result, reason=reason)
    out = n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    assert (out["ok"], out["code"]) == (False, code)
    assert out["data"] == {"arm_api_result": result, "arm_api_reason": reason}
    assert result in out["msg"] and "move_named" in out["msg"]
    assert out == refusal("move_named", b.move_reply)
    (cmd, fields), *rest = b.sent
    assert cmd == "move_named"
    # Only a move that got no answer may still have started: only it is stopped, by its id.
    assert rest == ([("stop", {"motion_id": fields["motion_id"]})] if result == "unreachable" else [])
    assert n._guard.holder is None and n._watchdog._armed is False


def test_lost_ack_stops_that_motion_and_frees_the_slot(caplog):
    for verb, params, cmd in ((NAMED, {"name": "ready", "control_source": "a"}, "move_named"),
                              (GRIPPER_CLOSE, {"control_source": "a"}, "gripper_close")):
        n, b = _node()
        b.move_reply = ArmReply.unreachable(f"no reply from arm_api within 1 s ({cmd})")
        b.reply = ArmReply(ok=False, result="not_active", reason="no active motion has this id")
        with caplog.at_level(logging.WARNING, logger="moveit_arm_node.node"):
            out = n.dispatch(verb, params)
        assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
        assert out["data"] == {"arm_api_result": "unreachable",
                               "arm_api_reason": b.move_reply.reason}
        (sent_cmd, fields), stop = b.sent
        mid = fields["motion_id"]
        assert sent_cmd == cmd and stop == ("stop", {"motion_id": mid})
        assert n._guard.holder is None and n._watchdog._armed is False
        assert any(r.levelno == logging.WARNING and mid in r.getMessage()
                   and "not_active" in r.getMessage() and "no active motion" in r.getMessage()
                   for r in caplog.records)
        caplog.clear()
    n, b = _node()  # the stop gets no answer either: answered all the same
    b.move_reply = ArmReply.unreachable("no reply")
    b.reply = ArmReply.unreachable("no reply")
    out = n.dispatch(NAMED, {"name": "ready"})
    assert out["data"] == {"arm_api_result": "unreachable", "arm_api_reason": "no reply"}
    assert [c for c, _ in b.sent] == ["move_named", "stop"] and n._guard.holder is None


def test_core_busy_maps_to_controller_busy():
    # Another app-port client (a CLI, a UI) is moving the arm.
    with FakeArmApi(auto_step=False) as arm:
        n = _install(MoveItArmNode(robot_id="arm-test", arm_bridge=DoraMoveitArmBridge(
            ArmApiClient(arm.addr, timeout_s=0.5))))
        assert arm.handle({"cmd": "move_named", "name": "ready", "motion_id": "cli1"})["ok"]
        out = n.dispatch(NAMED, {"name": "home", "control_source": "a"})
        assert (out["ok"], out["code"]) == (False, "CONTROLLER_BUSY")
        assert out["data"] == {"arm_api_result": "busy", "arm_api_reason": "arm motion is active"}
        assert n._guard.holder is None
        assert _start(n, GRIPPER_OPEN, {"control_source": "a"})  # the gripper is free


def test_second_arm_motion_while_pending_is_busy_without_sending():
    n, b = _node()
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    for params in ({"name": "home", "control_source": "a"}, {"name": "home", "control_source": "b"}):
        out = n.dispatch(NAMED, params)
        assert (out["ok"], out["code"]) == (False, "CONTROLLER_BUSY"), params
    out = n.dispatch(RELATIVE, {"dz": 0.01, "control_source": "a"})
    assert out["code"] == "CONTROLLER_BUSY"
    assert [c for c, _ in b.sent] == ["move_named"]
    assert n._guard.holder == "a"


def test_gripper_motion_may_run_beside_an_arm_motion():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    assert [c for c, _ in b.sent] == ["move_named", "gripper_close"]
    assert n.dispatch(GRIPPER_OPEN, {"control_source": "a"})["code"] == "CONTROLLER_BUSY"
    assert n.dispatch(GRIPPER_OPEN, {"control_source": "b"})["code"] == "CONTROLLER_BUSY"
    b.finish(mid, "SUCCEEDED")
    assert n.motion_outcome(mid)["ok"] is True
    assert n._guard.holder == "a"  # held while the gripper motion is unfinished
    b.finish(gid, "SUCCEEDED", result="reached")
    assert n.motion_outcome(gid)["ok"] is True
    assert n._guard.holder is None


def test_another_caller_is_busy_while_the_holder_has_a_motion():
    n, b = _node()
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    out = n.dispatch(GRIPPER_OPEN, {"control_source": "b"})
    assert (out["ok"], out["code"]) == (False, "CONTROLLER_BUSY")
    assert "'a'" in out["msg"]
    assert [c for c, _ in b.sent] == ["move_named"]


def test_refused_motion_releases_a_slot_it_took():
    n, b = _node()
    b.move_reply = ArmReply(ok=False, result="refused", reason="unknown_name")
    assert n.dispatch(NAMED, {"name": "nowhere", "control_source": "a"})["code"] == "INVALID_PARAMS"
    assert n._guard.holder is None
    b.move_reply = None
    mid = _start(n, NAMED, {"name": "ready", "control_source": "b"})  # the arm slot is free again
    assert n._guard.holder == "b"
    # A refusal while the holder still has another motion keeps the slot.
    b.move_reply = ArmReply(ok=False, result="refused", reason="no_end_effector")
    assert n.dispatch(GRIPPER_OPEN, {"control_source": "b"})["code"] == "INVALID_PARAMS"
    assert n._guard.holder == "b" and n._watchdog._armed is True
    b.finish(mid, "SUCCEEDED")
    assert n.motion_outcome(mid)["ok"] is True
    assert n._guard.holder is None


def test_watchdog_armed_while_a_motion_is_unfinished():
    n, b = _node()
    assert n._watchdog._armed is False
    mid = _start(n)
    assert n._watchdog._armed is True
    gid = _start(n, GRIPPER_OPEN, {})
    b.finish(mid, "SUCCEEDED")
    n.motion_outcome(mid)
    assert n._watchdog._armed is True  # the gripper motion is still unfinished
    b.finish(gid, "SUCCEEDED", result="reached")
    n.motion_outcome(gid)
    assert n._watchdog._armed is False


def test_estopped_node_refuses_motion_without_sending():
    n, b = _node()
    n.dispatch("robot.estop", {"reason": "x"})
    b.sent.clear()
    for verb, params in ((NAMED, {"name": "ready"}), (JOINTS, {"joints": [0.0] * 4}),
                         (POSE, {"position": [0.3, 0.0, 0.4]}), (RELATIVE, {"dz": 0.01}),
                         (GRIPPER_SET, {"position": 0.5}), (GRIPPER_OPEN, {}), (GRIPPER_CLOSE, {})):
        out = n.dispatch(verb, params)
        assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR"), verb
        assert "node is estopped" in out["msg"]
    assert b.sent == []
    assert n._guard.holder is None and n._watchdog._armed is False


def test_stop_sends_stop_without_motion_id_and_works_during_estop():
    n, b = _node()
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    assert n.dispatch(STOP, {}) == {"ok": True, "code": "0"}  # by anyone: the slot does not matter
    assert b.sent[-1] == ("stop", {})
    n.dispatch("robot.estop", {"reason": "x"})
    for params in ({}, {"control_source": "b"}, {"motion_id": "m1", "self": 1}):
        b.sent.clear()
        assert n.dispatch(STOP, params) == {"ok": True, "code": "0"}, params
        assert b.sent == [("stop", {})]
    b.reply = ArmReply.unreachable("no reply from arm_api")
    out = n.dispatch(STOP, {})
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["data"] == {"arm_api_result": "unreachable", "arm_api_reason": "no reply from arm_api"}


def test_outcomes():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    b.finish(mid, "SUCCEEDED")
    out = n.motion_outcome(mid)
    view = b.view()
    assert (out["ok"], out["code"]) == (True, "0")
    assert out["data"] == {
        "motion": view.record(mid),
        "joint_positions": view.part("joints")["positions"],
        "tool_pose": {"position": [0.3, 0.0, 0.5], "orientation": [0.0, 0.0, 0.0, 1.0],
                      "frame": "base"},
    }
    assert n._guard.holder is None and n._watchdog._armed is False
    for state, reason, msg in (("ABORTED", "ik_no_solution", "motion aborted: ik_no_solution"),
                               ("CANCELED", "user", "motion canceled: user"),
                               ("CANCELED", "estop", "motion canceled: estop")):
        mid = _start(n)
        b.finish(mid, state, reason)
        out = n.motion_outcome(mid)
        assert (out["ok"], out["code"], out["msg"]) == (False, "VENDOR_ERROR", msg)
        assert out["data"]["motion"]["state"] == state
    mid = _start(n, NAMED, {"name": "ready", "dry_run": True})
    plan = {"duration_s": 0.5, "points": 2, "max_joint_change_rad": 1.1, "final_joints": [0.0] * 4}
    b.finish(mid, "SUCCEEDED", plan=plan)
    out = n.motion_outcome(mid)
    assert out["data"]["motion"]["plan"] == plan and out["data"]["motion"]["executed"] is False


def test_outcome_after_the_deadman_says_heartbeat_timeout():
    record = {"motion_id": "m1", "state": "CANCELED", "reason": "user"}
    assert outcome(record, deadman=True)["msg"] == "motion canceled: heartbeat_timeout"
    assert outcome(record, deadman=False)["msg"] == "motion canceled: user"
    assert outcome({**record, "reason": "estop"}, deadman=True)["msg"] == "motion canceled: estop"
    assert outcome({**record, "state": "SUCCEEDED", "reason": ""}, deadman=True)["ok"] is True


def test_success_without_a_live_view_has_no_joints():
    n, b = _node()
    mid = _start(n)
    b.finish(mid, "SUCCEEDED")
    b.set_view(b.view().status, age_s=5.0)  # the last status is old: not connected
    out = n.motion_outcome(mid)
    assert out["ok"] is True and out["data"]["motion"]["state"] == "SUCCEEDED"
    assert (out["data"]["joint_positions"], out["data"]["tool_pose"]) == (None, None)


def test_motion_not_latest_in_status_is_looked_up():
    n, b = _node()
    mid = _start(n, RELATIVE, {"dx": 0.0})
    final = {"motion_id": mid, "cmd": "move_relative", "resource": "arm", "state": "SUCCEEDED",
             "phase": "done", "plan_only": False, "executed": False, "reason": "", "age_s": 0.1}
    b.lookups[mid] = ArmReply(ok=True, result="ok", motion_id=mid, motion=final)
    out = n.motion_outcome(mid)  # the status shows no record of it
    assert ("motion", {"motion_id": mid}) in b.sent
    assert out["ok"] is True and out["data"]["motion"] == final


def test_final_record_from_the_ack_is_used():
    n, b = _node()
    final = {"motion_id": "x", "cmd": "move_relative", "resource": "arm", "state": "ABORTED",
             "phase": "done", "plan_only": False, "executed": False, "reason": "joint_jump"}
    b.move_reply = ArmReply(ok=True, result="ok", reason="adopted", motion=final)
    mid = _start(n, RELATIVE, {"dz": 0.05})
    b.set_view(b.view().status, error="arm_api not reachable")  # no status, no lookup
    out = n.motion_outcome(mid)
    assert (out["ok"], out["msg"]) == (False, "motion aborted: joint_jump")
    assert [c for c, _ in b.sent] == ["move_relative"]


def test_motion_lost_when_arm_command_restarts():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    assert n.motion_outcome(mid) is None
    b.set_view(arm_status())  # a new instance_id: arm_command restarted, its history is gone
    out = n.motion_outcome(mid)
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert "arm_command restarted" in out["msg"]
    assert n._guard.holder is None and n._watchdog._armed is False


def test_motion_acked_by_the_new_instance_is_kept():
    # arm_command restarted just before the motion went out: the new instance knows it.
    n, b = _node()
    mid = _start(n)
    b.set_view(arm_status())
    active = {"motion_id": mid, "cmd": "move_named", "resource": "arm", "state": "ACTIVE",
              "phase": "executing", "plan_only": False, "executed": True, "reason": ""}
    b.lookups[mid] = ArmReply(ok=True, result="ok", motion_id=mid, motion=active)
    assert n.motion_outcome(mid) is None
    b.finish(mid, "SUCCEEDED")
    assert n.motion_outcome(mid)["ok"] is True


def test_motion_stopped_by_another_client_resolves():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    b.finish(mid, "CANCELED", "user")  # a CLI on the app port sent stop
    out = n.motion_outcome(mid)
    assert (out["ok"], out["code"], out["msg"]) == (False, "VENDOR_ERROR", "motion canceled: user")
    assert n._guard.holder is None and n._watchdog._armed is False
    assert _start(n, NAMED, {"name": "home", "control_source": "b"})


def test_motion_verb_while_arm_api_down_answers_at_once():
    bridge = DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{closed_udp_port()}", timeout_s=0.5))
    n = _install(MoveItArmNode(robot_id="arm-test", arm_bridge=bridge))
    t0 = time.monotonic()
    out = n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    assert time.monotonic() - t0 < 0.4
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["data"]["arm_api_result"] == "unreachable"
    assert n._guard.holder is None and n._watchdog._armed is False


def test_abandon_motion_sends_stop_and_answers_bridge_timeout():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    out = n.abandon_motion(mid)
    assert (out["ok"], out["code"]) == (False, "BRIDGE_TIMEOUT")
    assert out["data"] == {"motion_id": mid, "stop": "ok"}
    assert b.sent[-1] == ("stop", {})
    assert n._guard.holder is None and n._watchdog._armed is False


def test_reply_deadline(monkeypatch):
    monkeypatch.delenv("MOTION_REPLY_DEADLINE_S", raising=False)
    assert MoveItArmNode(robot_id="arm-test").reply_deadline_s() == 35.0
    n, b = _node()
    assert n.reply_deadline_s() == 35.0  # arm_api's motion_timeout_s 30 + 5
    caps = arm_capabilities()
    caps["limits"]["motion_timeout_s"] = 12.0
    b.set_view(arm_status(), caps)
    assert n.reply_deadline_s() == 17.0
    monkeypatch.setenv("MOTION_REPLY_DEADLINE_S", "0.5")
    assert n.reply_deadline_s() == 0.5
    for bad in ("soon", "nan", "-1"):
        monkeypatch.setenv("MOTION_REPLY_DEADLINE_S", bad)
        assert n.reply_deadline_s() == 17.0, bad


def test_an_error_during_the_send_frees_the_slot_and_stops_that_motion():
    n, b = _node()

    def broken_move(cmd: str, **fields: Any) -> ArmReply:
        b.sent.append((cmd, dict(fields)))  # it may have gone out before the error
        raise RuntimeError("socket gone")

    b.move = broken_move  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="socket gone"):
        n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    (cmd, fields), stop = b.sent
    assert cmd == "move_named" and stop == ("stop", {"motion_id": fields["motion_id"]})
    assert n._motions == {} and n._guard.holder is None and n._watchdog._armed is False
    del b.move
    assert _start(n, NAMED, {"name": "home", "control_source": "b"})


def test_an_error_after_the_acknowledgement_frees_the_slot_and_stops_that_motion():
    n, b = _node()

    def broken_arm() -> None:
        raise RuntimeError("watchdog broken")

    n._watchdog.arm = broken_arm  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="watchdog broken"):
        n.dispatch(GRIPPER_CLOSE, {"control_source": "a"})
    (cmd, fields), stop = b.sent
    assert cmd == "gripper_close" and stop == ("stop", {"motion_id": fields["motion_id"]})
    assert n._motions == {} and n._guard.holder is None


def test_a_failing_stop_after_an_error_still_frees_the_slot():
    n, b = _node()

    def broken(*_a: Any, **_kw: Any) -> ArmReply:
        raise RuntimeError("bridge broken")

    b.move = broken  # type: ignore[method-assign]
    b.stop = broken  # type: ignore[method-assign]
    with pytest.raises(RuntimeError, match="bridge broken"):
        n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    assert n._motions == {} and n._guard.holder is None


def test_a_move_that_never_went_out_is_not_stopped():
    # The capabilities could not be read before the move: nothing was sent, so nothing to stop.
    n, b = _node()
    b.move_reply = ArmReply.unreachable("arm_api not reachable (capabilities)", sent=False)
    out = n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["data"] == {"arm_api_result": "unreachable",
                           "arm_api_reason": "arm_api not reachable (capabilities)"}
    assert b.sent == [] and n._guard.holder is None and n._watchdog._armed is False


def test_motion_verb_while_arm_api_down_sends_no_stop():
    bridge = DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{closed_udp_port()}", timeout_s=0.5))
    n = _install(MoveItArmNode(robot_id="arm-test", arm_bridge=bridge))
    stops: list[Any] = []
    bridge.stop = lambda **kw: stops.append(kw)  # type: ignore[method-assign]
    out = n.dispatch(NAMED, {"name": "ready", "control_source": "a"})
    assert out["data"]["arm_api_result"] == "unreachable" and stops == []
