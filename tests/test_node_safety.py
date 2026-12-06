"""Safety over a FakeArmBridge: the deadman, latches at the robot and robot.release_control."""
from __future__ import annotations

import logging
import time
from typing import Any

import pytest

from moveit_arm_node.arm_bridge import ArmReply
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_status

RID = "arm-test"
P = "vendor.dora_moveit.arm."
NAMED = P + "motion.move_to_named"
JOINTS = P + "motion.move_to_joint_state"
POSE = P + "motion.move_to_pose"
RELATIVE = P + "motion.move_relative"
STOP = P + "motion.stop"
GRIPPER_SET = P + "gripper.set"
GRIPPER_OPEN = P + "gripper.open"
GRIPPER_CLOSE = P + "gripper.close"
MOTION_VERBS = {NAMED: {"name": "ready"}, JOINTS: {"joints": [0.0] * 4},
                POSE: {"position": [0.3, 0.0, 0.4]}, RELATIVE: {"dz": 0.01},
                GRIPPER_SET: {"position": 0.5}, GRIPPER_OPEN: {}, GRIPPER_CLOSE: {}}


def _node(heartbeat_timeout_ms: int = 1000) -> tuple[MoveItArmNode, FakeArmBridge]:
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id=RID, heartbeat_timeout_ms=heartbeat_timeout_ms, arm_bridge=b)
    n.install_common_verbs()
    n.install_state_verbs()
    n.install_motion_verbs()
    n.install_gripper_verbs()
    b.set_view(arm_status())
    return n, b


def _start(n: MoveItArmNode, verb: str = NAMED, params: dict[str, Any] | None = None) -> str:
    out = n.dispatch(verb, {"name": "ready"} if params is None else params)
    assert out["code"] == "DEFERRED", out
    return str(out["data"]["motion_id"])


def _expire(n: MoveItArmNode) -> None:
    """Let the heartbeat lapse and tick until the deadman fires."""
    deadline = time.monotonic() + 2.0
    while not n.is_estopped and time.monotonic() < deadline:
        time.sleep(0.005)
        n.tick_watchdog()
    assert n.is_estopped


def _cmds(b: FakeArmBridge) -> list[str]:
    return [c for c, _ in b.sent]


# ---- the deadman ----


def test_deadman_sends_stop_and_latches():
    n, b = _node(heartbeat_timeout_ms=20)
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    time.sleep(0.05)
    n.tick_watchdog()
    cmds = _cmds(b)
    assert cmds.count("stop") == 1 and "estop" not in cmds
    assert b.sent[-1] == ("stop", {})  # no motion_id: always sent, holds the arm and the gripper
    assert (n.is_estopped, n.estop_reason) == (True, "heartbeat_timeout")
    assert n._watchdog._armed is False
    assert n.drain_safety_events() == [
        {"kind": "heartbeat_timeout", "robot_id": RID, "stop": "ok", "seq": 1}]
    n.tick_watchdog()  # fires once
    assert _cmds(b).count("stop") == 1 and n.drain_safety_events() == []
    out = n.dispatch(NAMED, {"name": "home", "control_source": "a"})
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["msg"] == "node is estopped: heartbeat_timeout"


def test_deadman_reply_says_heartbeat_timeout():
    n, b = _node(heartbeat_timeout_ms=20)
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    _expire(n)
    b.finish(mid, "CANCELED", "user")  # what arm_api says after the stop
    out = n.motion_outcome(mid)
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert out["msg"] == "motion canceled: heartbeat_timeout"
    assert out["data"]["motion"]["reason"] == "user"  # the record as arm_api has it
    b.finish(gid, "CANCELED", "user")
    assert n.motion_outcome(gid)["msg"] == "motion canceled: heartbeat_timeout"
    assert n._guard.holder is None


def test_heartbeats_keep_the_motion_going():
    n, b = _node(heartbeat_timeout_ms=60)
    _start(n)
    for _ in range(4):  # 120 ms in all, twice the timeout
        time.sleep(0.03)
        assert n.dispatch("robot.heartbeat", {})["ok"] is True
        n.tick_watchdog()
    assert "stop" not in _cmds(b) and n.is_estopped is False
    assert n._watchdog._armed is True
    _expire(n)  # and without them it fires
    assert _cmds(b).count("stop") == 1


def test_deadman_not_armed_without_a_motion():
    n, b = _node(heartbeat_timeout_ms=20)
    time.sleep(0.05)
    n.tick_watchdog()
    assert n.is_estopped is False and b.sent == []
    mid = _start(n)
    b.finish(mid, "SUCCEEDED")
    assert n.motion_outcome(mid)["ok"] is True  # the last unfinished motion is answered
    time.sleep(0.05)
    n.tick_watchdog()
    assert n.is_estopped is False and "stop" not in _cmds(b)
    assert n.drain_safety_events() == []


def test_deadman_is_off_when_the_timeout_is_zero():
    n, b = _node(heartbeat_timeout_ms=0)
    _start(n)
    time.sleep(0.02)
    n.tick_watchdog()
    assert n.is_estopped is False and "stop" not in _cmds(b)


def test_deadman_stop_unreachable_still_latches_and_reports():
    n, b = _node(heartbeat_timeout_ms=20)
    _start(n)
    b.reply = ArmReply.unreachable("no reply from arm_api")
    _expire(n)
    assert (n.is_estopped, n.estop_reason) == (True, "heartbeat_timeout")
    assert _cmds(b).count("stop") == 1  # the bridge itself retries once
    (event,) = n.drain_safety_events()
    assert (event["kind"], event["stop"]) == ("heartbeat_timeout", "unreachable")


def test_deadman_does_not_hold_the_node_lock_across_the_stop():
    n, b = _node(heartbeat_timeout_ms=20)
    _start(n)
    held: list[bool] = []
    stop = b.stop

    def stop_and_check(**fields: Any) -> ArmReply:
        # Another thread could not take the lock while the stop is under way.
        held.append(n._motions_lock._is_owned())  # type: ignore[attr-defined]
        return stop(**fields)

    b.stop = stop_and_check  # type: ignore[method-assign]
    _expire(n)
    assert held == [False]


def test_latch_shows_its_reason_with_it():
    # A reader on another thread never sees the latch without its reason: it is written first.
    seen: list[str | None] = []

    class Spy(MoveItArmNode):
        def __setattr__(self, name: str, value: Any) -> None:
            if name == "is_estopped" and value is True:
                seen.append(self.estop_reason)
            super().__setattr__(name, value)

    for latch in (lambda n: n.dispatch("robot.estop", {"reason": "manual"}),
                  lambda n: n._on_heartbeat_timeout(time.monotonic())):
        spy = Spy(robot_id=RID, arm_bridge=FakeArmBridge())
        spy.install_common_verbs()
        latch(spy)
    assert seen == ["manual", "heartbeat_timeout"]


def test_motion_acked_after_the_deadman_fired_is_stopped(caplog):
    # Heartbeats wait behind the event thread while it sends a motion: the deadman can fire
    # during the send, and the motion is then acknowledged after the latch.
    n, b = _node(heartbeat_timeout_ms=20)
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})  # arms the deadman
    move = b.move

    def slow_move(cmd: str, **fields: Any) -> ArmReply:
        reply = move(cmd, **fields)
        time.sleep(0.05)  # the round trip outlasts the heartbeat timeout
        n.tick_watchdog()  # the watchdog worker fires meanwhile
        assert n.is_estopped
        return reply

    b.move = slow_move  # type: ignore[method-assign]
    with caplog.at_level(logging.WARNING, logger="moveit_arm_node.node"):
        out = n.dispatch(GRIPPER_CLOSE, {"control_source": "a"})
    assert out["code"] == "DEFERRED"
    gid = out["data"]["motion_id"]
    assert b.sent[1:] == [("gripper_close", {"motion_id": gid}), ("stop", {}),
                          ("stop", {"motion_id": gid})]
    assert n._watchdog._armed is False  # not armed again by the late acknowledgement
    assert any(r.levelno == logging.WARNING and gid in r.getMessage() for r in caplog.records)
    b.finish(gid, "CANCELED", "user")
    assert n.motion_outcome(gid)["msg"] == "motion canceled: heartbeat_timeout"
    b.finish(mid, "CANCELED", "user")
    assert n.motion_outcome(mid)["msg"] == "motion canceled: heartbeat_timeout"


def test_motion_acked_while_latched_is_marked_even_if_the_deadman_missed_it():
    n, b = _node()
    move = b.move

    def move_then_latch(cmd: str, **fields: Any) -> ArmReply:
        reply = move(cmd, **fields)
        n._on_heartbeat_timeout(time.monotonic())
        n._motions["arm"].deadman = False  # as if reserved after the deadman's marking
        return reply

    b.move = move_then_latch  # type: ignore[method-assign]
    mid = _start(n)
    assert b.sent[-1] == ("stop", {"motion_id": mid}) and n._watchdog._armed is False
    b.finish(mid, "CANCELED", "user")
    assert n.motion_outcome(mid)["msg"] == "motion canceled: heartbeat_timeout"


def test_deadman_is_armed_with_a_fresh_heartbeat():
    # arm() sets its flag before its time and the watchdog worker ticks on another thread: with
    # an old heartbeat in place, a tick in between would fire at once. The node beats first.
    n, _ = _node(heartbeat_timeout_ms=200)
    n._watchdog.heartbeat()
    time.sleep(0.25)  # that heartbeat is older than the timeout now
    wd = n._watchdog
    arm = wd.arm

    def arm_with_a_tick_in_between() -> None:
        wd._armed = True
        wd.tick()
        arm()

    wd.arm = arm_with_a_tick_in_between  # type: ignore[method-assign]
    _start(n)
    assert n.is_estopped is False and n._watchdog._armed is True


# ---- a latch at the robot ----


def test_external_latch_raises_one_safety_event():
    n, b = _node()
    b.set_view(arm_status(latch_reason="operator"))
    n.poll_arm()
    n.poll_arm()
    assert n.drain_safety_events() == [{"kind": "estop", "source": "arm_api", "robot_id": RID,
                                        "reason": "arm_api:operator", "seq": 1}]
    assert n.is_estopped is False  # shown in the state, not latched in the node
    assert n.state_snapshot()["estop_reason"] == "arm_api:operator"
    b.set_view(arm_status())  # released at the robot
    n.poll_arm()
    b.set_view(arm_status(latch_reason="operator"))  # and latched again: a new event
    n.poll_arm()
    n.poll_arm()
    assert [e["reason"] for e in n.drain_safety_events()] == ["arm_api:operator"]


def test_external_latch_is_reported_once_across_an_outage():
    n, b = _node()
    b.set_view(arm_status(latch_reason="operator"))
    n.poll_arm()
    b.set_view(arm_status(latch_reason="operator"), error="arm_api not reachable")
    n.poll_arm()
    b.set_view(arm_status(latch_reason="operator"))
    n.poll_arm()
    assert len(n.drain_safety_events()) == 1


def test_no_external_event_while_arm_api_is_not_connected():
    n, b = _node()
    b.set_view(arm_status(latch_reason="operator"), age_s=5.0)  # an old status
    n.poll_arm()
    assert n.drain_safety_events() == []


def test_no_external_event_when_the_node_estopped_itself():
    n, b = _node()
    n.dispatch("robot.estop", {"reason": "manual"})
    assert [e["kind"] for e in n.drain_safety_events()] == ["estop"]
    b.set_view(arm_status(latch_reason="estop"))  # arm_api latched by the node's estop
    n.poll_arm()
    n.poll_arm()
    assert n.drain_safety_events() == []


def test_no_external_event_after_the_deadman_latched_the_node():
    n, b = _node(heartbeat_timeout_ms=20)
    _start(n)
    _expire(n)
    n.drain_safety_events()
    b.set_view(arm_status(latch_reason="operator"))
    n.poll_arm()
    assert n.drain_safety_events() == []


def test_node_latch_persists_after_release_at_the_robot():
    n, b = _node()
    n.dispatch("robot.estop", {"reason": "manual"})
    b.set_view(arm_status(latch_reason="estop"))
    n.poll_arm()
    b.set_view(arm_status())  # a person at the robot released arm_api's latch
    n.poll_arm()
    snap = n.state_snapshot()
    assert (snap["estopped"], snap["estop_reason"]) == (True, "manual")
    assert snap["arm_api"]["latched"] is False
    b.sent.clear()
    for verb, params in MOTION_VERBS.items():
        out = n.dispatch(verb, params)
        assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR"), verb
        assert out["msg"] == "node is estopped: manual"
    assert b.sent == []
    assert n.dispatch(STOP, {}) == {"ok": True, "code": "0"}  # stop still works


# ---- robot.release_control ----


def test_release_control_by_holder_stops_the_active_motion():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    assert n.dispatch("robot.release_control", {"control_source": "a"}) == {"ok": True, "code": "0"}
    assert b.sent[-1] == ("stop", {"motion_id": mid})  # the arm first; it holds both
    assert _cmds(b).count("stop") == 1
    assert n._guard.holder is None and n._watchdog._armed is False
    b.finish(mid, "CANCELED", "user")
    b.finish(gid, "CANCELED", "user")
    assert n.motion_outcome(mid)["msg"] == "motion canceled: user"  # resolved as usual
    assert n.motion_outcome(gid)["msg"] == "motion canceled: user"
    n, b = _node()  # only a gripper motion: that one is named
    gid = _start(n, GRIPPER_OPEN, {"control_source": "a"})
    n.dispatch("robot.release_control", {"control_source": "a"})
    assert b.sent[-1] == ("stop", {"motion_id": gid})


def test_release_control_tries_the_next_motion_when_one_has_ended():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    replies = [ArmReply(ok=False, result="not_active", reason="no active motion has this id"),
               ArmReply(ok=True, result="ok")]
    stop = b.stop

    def scripted_stop(**fields: Any) -> ArmReply:
        stop(**fields)
        return replies.pop(0)

    b.stop = scripted_stop  # type: ignore[method-assign]
    n.dispatch("robot.release_control", {"control_source": "a"})
    assert b.sent[-2:] == [("stop", {"motion_id": mid}), ("stop", {"motion_id": gid})]
    assert n._guard.holder is None and n._watchdog._armed is False


def test_release_control_by_non_holder_is_noop():
    n, b = _node()
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    for source in ("stranger", ""):
        out = n.dispatch("robot.release_control", {"control_source": source})
        assert out == {"ok": True, "code": "0"}  # idempotent; never an error
    assert n._guard.holder == "a"
    assert n._watchdog._armed is True  # the holder is still watched
    assert _cmds(b) == ["move_named"]


def test_release_control_does_not_hold_the_node_lock_across_the_stop():
    n, b = _node()
    _start(n, NAMED, {"name": "ready", "control_source": "a"})
    held: list[bool] = []
    stop = b.stop

    def stop_and_check(**fields: Any) -> ArmReply:
        held.append(n._motions_lock._is_owned())  # type: ignore[attr-defined]
        return stop(**fields)

    b.stop = stop_and_check  # type: ignore[method-assign]
    n.dispatch("robot.release_control", {"control_source": "a"})
    assert held == [False]


def test_release_is_never_sent():
    n, b = _node()
    valid: dict[str, dict[str, Any]] = {
        "robot.heartbeat": {}, "robot.get_capabilities": {},
        P + "state.describe": {}, P + "state.get": {},
        **{verb: {**params, "control_source": "a"} for verb, params in MOTION_VERBS.items()},
        STOP: {},
        "robot.release_control": {"control_source": "a"},  # the gripper.close motion is unfinished
        "robot.estop": {"reason": "x"},
    }
    assert set(valid) == set(n._verbs)  # every registered verb
    for verb, params in valid.items():
        out = n.dispatch(verb, params)
        if out.get("code") == "DEFERRED":
            if verb != GRIPPER_CLOSE:
                mid = out["data"]["motion_id"]
                b.finish(mid, "SUCCEEDED")
                assert n.motion_outcome(mid)["ok"] is True, verb
        else:
            assert out["ok"] is True, (verb, out)
    sent = _cmds(b)
    assert "release" not in sent
    assert set(sent) == {"move_named", "move_joints", "move_pose", "move_relative", "gripper",
                         "gripper_open", "gripper_close", "stop", "estop"}


# ---- the node stopping ----


def test_stop_unfinished_names_each_unfinished_motion_until_one_acts():
    n, b = _node()
    assert n.stop_unfinished() == [] and b.sent == []  # nothing unfinished: nothing sent
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    b.sent.clear()
    replies = [ArmReply(ok=False, result="not_active", reason="no active motion has this id"),
               ArmReply(ok=True, result="ok")]
    stop = b.stop
    held: list[bool] = []

    def scripted_stop(**fields: Any) -> ArmReply:
        held.append(n._motions_lock._is_owned())  # type: ignore[attr-defined]
        stop(**fields)
        return replies.pop(0)

    b.stop = scripted_stop  # type: ignore[method-assign]
    assert n.stop_unfinished() == [mid, gid]
    assert b.sent == [("stop", {"motion_id": mid}), ("stop", {"motion_id": gid})]
    assert held == [False, False]  # outside the node lock
    b.stop = stop  # type: ignore[method-assign]
    b.sent.clear()
    n.stop_unfinished()  # a stop that acts holds the arm and the gripper: one is enough
    assert b.sent == [("stop", {"motion_id": mid})]


def test_stop_unfinished_survives_a_failing_stop():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    gid = _start(n, GRIPPER_CLOSE, {"control_source": "a"})
    calls: list[str | None] = []

    def failing_stop(*, motion_id: str | None = None) -> ArmReply:
        calls.append(motion_id)
        raise RuntimeError("socket gone")

    b.stop = failing_stop  # type: ignore[method-assign]
    assert n.stop_unfinished() == [mid, gid]
    assert calls == [mid, gid]


# ---- a deadman that fires after a latch; release_control whose stop is not answered ----


def test_deadman_after_an_estop_keeps_the_reason_and_sends_no_stop():
    n, b = _node(heartbeat_timeout_ms=20)
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    n.dispatch("robot.estop", {"reason": "manual"})
    assert [e["kind"] for e in n.drain_safety_events()] == ["estop"]
    sent = len(b.sent)
    n._on_heartbeat_timeout(time.monotonic())  # a tick that raced the estop's disarm
    assert (n.is_estopped, n.estop_reason) == (True, "manual")
    assert b.sent[sent:] == [] and n.drain_safety_events() == []
    b.finish(mid, "CANCELED", "estop")
    assert n.motion_outcome(mid)["msg"] == "motion canceled: estop"  # not heartbeat_timeout


def test_deadman_after_its_own_latch_sends_no_second_stop():
    n, b = _node(heartbeat_timeout_ms=20)
    _start(n)
    _expire(n)
    assert _cmds(b).count("stop") == 1
    n._on_heartbeat_timeout(time.monotonic())
    assert _cmds(b).count("stop") == 1 and n.estop_reason == "heartbeat_timeout"
    assert len(n.drain_safety_events()) == 1


@pytest.mark.parametrize("result", ["unreachable", "refused_port", "estop_active"])
def test_release_control_keeps_the_deadman_armed_unless_its_stop_was_taken(result):
    n, b = _node(heartbeat_timeout_ms=20)
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    b.reply = ArmReply(ok=False, result=result, reason="x")
    assert n.dispatch("robot.release_control", {"control_source": "a"}) == {"ok": True, "code": "0"}
    assert b.sent[-1] == ("stop", {"motion_id": mid})
    assert n._guard.holder is None  # the slot is freed all the same
    assert n._watchdog._armed is True  # the motion may still run: still watched
    b.reply = ArmReply(ok=True, result="ok")
    _expire(n)  # without heartbeats the deadman fires and stops the arm and the gripper
    assert b.sent[-1] == ("stop", {}) and n.estop_reason == "heartbeat_timeout"


def test_release_control_without_a_motion_disarms():
    n, b = _node()
    mid = _start(n, NAMED, {"name": "ready", "control_source": "a"})
    b.reply = ArmReply(ok=False, result="not_active", reason="no active motion has this id")
    n.dispatch("robot.release_control", {"control_source": "a"})
    assert n._watchdog._armed is False
    b.finish(mid, "SUCCEEDED")
    n.motion_outcome(mid)
    n._guard.acquire("b")  # a holder without a motion: nothing to stop
    b.sent.clear()
    n.dispatch("robot.release_control", {"control_source": "b"})
    assert b.sent == [] and n._guard.holder is None and n._watchdog._armed is False
