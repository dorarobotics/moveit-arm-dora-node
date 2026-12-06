"""Runtime/event-loop tests: a fake dora node, the real DoraMoveitArmBridge, and arm_api 1.0
served over UDP by FakeArmApi."""
from __future__ import annotations

import json
import socket
import threading
import time
from collections.abc import Callable, Iterator
from typing import Any

import pyarrow as pa
import pytest

from moveit_arm_node.arm_api import ArmApiClient
from moveit_arm_node.arm_bridge import DoraMoveitArmBridge
from moveit_arm_node.declarations import arm_declaration
from moveit_arm_node.fake_arm_api import READY, FakeArmApi
from moveit_arm_node.node import MoveItArmNode
from moveit_arm_node.runtime import MoveItArmRuntime
from tests.fakes import closed_udp_port

RID = "arm-001"
ROBOT_VERBS = ["robot.estop", "robot.get_capabilities", "robot.heartbeat",
               "robot.release_control"]
STATE_VERBS = ["vendor.dora_moveit.arm.state.describe", "vendor.dora_moveit.arm.state.get"]
NAMED = "vendor.dora_moveit.arm.motion.move_to_named"
RELATIVE = "vendor.dora_moveit.arm.motion.move_relative"
GRIPPER_CLOSE = "vendor.dora_moveit.arm.gripper.close"


class FakeDoraNode:
    """Records send_output calls; decodes the pyarrow/JSON payloads."""

    def __init__(self) -> None:
        self.outputs: list[tuple[str, Any]] = []

    def send_output(self, output_id: str, data: Any) -> None:
        self.outputs.append((output_id, json.loads(data.to_pylist()[0])))

    def by_id(self, output_id: str) -> list[Any]:
        return [payload for (oid, payload) in list(self.outputs) if oid == output_id]


class PyEventLike:
    """Stock dora-rs events: subscript-only, no ``.get``."""

    def __init__(self, **fields: Any) -> None:
        self._fields = fields

    def __getitem__(self, key: str) -> Any:
        return self._fields[key]


@pytest.fixture
def arm() -> Iterator[FakeArmApi]:
    fake = FakeArmApi(auto_step=False).start()
    yield fake
    fake.stop()


def _runtime(addr: str, heartbeat_timeout_ms: int = 1000,
             motion: bool = False) -> tuple[MoveItArmRuntime, MoveItArmNode]:
    bridge = DoraMoveitArmBridge(ArmApiClient(addr, timeout_s=0.5))
    node = MoveItArmNode(robot_id=RID, heartbeat_timeout_ms=heartbeat_timeout_ms,
                         arm_bridge=bridge)
    node.install_common_verbs()
    node.install_state_verbs()
    if motion:
        node.install_motion_verbs()
        node.install_gripper_verbs()
    return MoveItArmRuntime(node), node


def _cmd_request(verb: str, params: dict[str, Any], request_id: str = "r1",
                 target: str | None = RID) -> dict[str, Any]:
    env = {"verb": verb, "params": params, "request_id": request_id, "target": target}
    return {"type": "INPUT", "id": "cmd_request", "value": pa.array([json.dumps(env)])}


def _call(rt: MoveItArmRuntime, verb: str, params: dict[str, Any] | None = None) -> Any:
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(verb, params or {}), fake)
    (resp,) = fake.by_id("cmd_response")
    return resp


def _wait_for(cond: Callable[[], bool], timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def _verbs(advert: dict[str, Any]) -> list[str]:
    return [c["verb"] for c in advert["commands"]]


def test_start_publishes_an_advert_at_once():
    rt, _ = _runtime(f"127.0.0.1:{closed_udp_port()}")  # arm_api is not running
    fake = FakeDoraNode()
    rt.start(fake)
    try:
        oid, advert = fake.outputs[0]  # before any worker ran
    finally:
        rt.stop()
    assert oid == "capabilities"
    assert advert["robot_id"] == RID and advert["arm"] is None
    assert _verbs(advert) == ROBOT_VERBS


def test_advert_reemitted_when_capabilities_arrive():
    port = closed_udp_port()
    rt, _ = _runtime(f"127.0.0.1:{port}")
    fake = FakeDoraNode()
    rt.start(fake)
    try:
        rt.poll_arm_once(fake)  # arm_api is not running yet: nothing new to say
        assert len(fake.by_id("capabilities")) == 1
        with FakeArmApi(port=port, auto_step=False) as arm:
            rt.poll_arm_once(fake)
            adverts = fake.by_id("capabilities")
            assert len(adverts) == 2  # emitted once, by this poll or the status worker
            rt.poll_arm_once(fake)
            assert len(fake.by_id("capabilities")) == 2  # unchanged: not emitted again
            caps = arm.handle({"cmd": "capabilities"})["capabilities"]
    finally:
        rt.stop()
    assert adverts[1]["arm"] == arm_declaration(caps)
    assert _verbs(adverts[1]) == ROBOT_VERBS + STATE_VERBS
    assert adverts[1]["model"] == "fake_arm"


def test_advert_reemitted_on_instance_change(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.poll_arm_once(fake)
    rt.poll_arm_once(fake)
    (first,) = fake.by_id("capabilities")
    arm.restart()
    rt.poll_arm_once(fake)
    adverts = fake.by_id("capabilities")
    assert len(adverts) == 2
    assert adverts[1]["arm"]["instance_id"] == arm.instance_id != first["arm"]["instance_id"]


def test_advert_falls_back_to_minimal_when_a_restart_fails_the_port_check(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.poll_arm_once(fake)
    arm.operator_port = arm.port  # the restarted app reports this port as its operator port
    arm.restart()
    rt.poll_arm_once(fake)
    adverts = fake.by_id("capabilities")
    assert len(adverts) == 2 and adverts[0]["arm"] is not None
    assert adverts[1]["arm"] is None and adverts[1]["model"] == "arm"
    assert _verbs(adverts[1]) == ROBOT_VERBS  # the registered node-local and safety verbs
    resp = _call(rt, "vendor.dora_moveit.arm.state.describe")
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert "no capabilities" in resp["msg"] and "operator port" in resp["msg"]


def test_on_event_dispatches_and_echoes_request_id(arm):
    rt, _ = _runtime(arm.addr)
    resp = _call(rt, "robot.heartbeat")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (True, "0", "r1")
    assert arm.requests == []  # node-local


def test_on_event_accepts_a_request_without_target(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request("robot.heartbeat", {}, target=None), fake)
    assert len(fake.by_id("cmd_response")) == 1


def test_on_event_takes_subscript_only_events(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    ev = _cmd_request("robot.heartbeat", {})
    assert rt.on_event(PyEventLike(**ev), fake) is True
    assert fake.by_id("cmd_response")[0]["ok"] is True
    assert rt.on_event(PyEventLike(type="STOP"), fake) is False


def test_on_event_drops_foreign_target(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request("robot.estop", {}, target="other"), fake)
    assert fake.outputs == []
    assert arm.requests == []


def test_on_event_ignores_other_inputs(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    ev = {"type": "INPUT", "id": "joint_positions", "value": pa.array([json.dumps([0.0])])}
    assert rt.on_event(ev, fake) is True
    assert rt.on_event({"type": "ERROR", "error": "x"}, fake) is True
    assert fake.outputs == []


def test_on_event_malformed_json_does_not_crash(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    for value in (pa.array(["{nope"]), pa.array([json.dumps([1, 2])]), pa.array([], pa.string())):
        ev = {"type": "INPUT", "id": "cmd_request", "value": value}
        assert rt.on_event(ev, fake) is True
    assert fake.outputs == []


def test_on_event_without_verb_is_invalid_params(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    env = {"request_id": "x", "target": RID}
    rt.on_event({"type": "INPUT", "id": "cmd_request", "value": pa.array([json.dumps(env)])},
                fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "INVALID_PARAMS", "x")


def test_on_event_stop_returns_false(arm):
    rt, _ = _runtime(arm.addr)
    assert rt.on_event({"type": "STOP"}, FakeDoraNode()) is False


def test_estop_reaches_arm_api(arm):
    rt, _ = _runtime(arm.addr)
    assert _call(rt, "robot.estop", {"reason": "manual"})["ok"] is True
    assert arm.latched is True
    assert [(r["cmd"], r.get("reason")) for r in arm.requests] == [("estop", "manual")]
    rt.poll_arm_once(FakeDoraNode())
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    state = fake.by_id("state")[0]
    assert (state["estopped"], state["estop_reason"]) == (True, "manual")
    assert state["arm_api"]["latched"] is True
    (event,) = fake.by_id("safety_event")
    assert (event["kind"], event["robot_id"], event["reason"]) == ("estop", RID, "manual")


def test_estop_when_arm_api_is_not_running():
    rt, node = _runtime(f"127.0.0.1:{closed_udp_port()}")
    t0 = time.monotonic()
    resp = _call(rt, "robot.estop", {"reason": "manual"})
    assert time.monotonic() - t0 < 0.4  # refused at once, no timeout wait
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert resp["data"]["arm_api_result"] == "unreachable"
    assert node.is_estopped is True


def test_arm_api_not_running():
    rt, _ = _runtime(f"127.0.0.1:{closed_udp_port()}")
    resp = _call(rt, "vendor.dora_moveit.arm.state.describe")
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert "no capabilities" in resp["msg"]
    rt.poll_arm_once(FakeDoraNode())
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    state = fake.by_id("state")[0]
    assert state["arm_api"]["connected"] is False
    assert "not reachable" in state["arm_api"]["error"]
    assert state["joint_positions"] is None


def test_state_verbs_over_arm_api(arm):
    rt, _ = _runtime(arm.addr)
    rt.poll_arm_once(FakeDoraNode())
    resp = _call(rt, "vendor.dora_moveit.arm.state.get")
    assert resp["ok"] is True
    assert resp["data"]["joint_positions"] == arm.joints
    assert resp["data"]["arm_api"]["instance_id"] == arm.instance_id
    resp = _call(rt, "vendor.dora_moveit.arm.state.describe")
    assert resp["data"]["named_poses"] == ["home", "ready", "safe"]


def test_the_operator_port_silences_the_node(arm):
    arm.operator_port = arm.port  # arm_api reports this port as its operator port
    rt, _ = _runtime(arm.addr)
    rt.poll_arm_once(FakeDoraNode())
    resp = _call(rt, "robot.estop", {"reason": "x"})
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert resp["data"]["arm_api_result"] == "refused_port"
    assert [r["cmd"] for r in arm.requests] == ["capabilities"]  # nothing else was sent
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    assert "operator port" in fake.by_id("state")[0]["arm_api"]["error"]


def test_publish_state_once_emits_snapshot(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.publish_state_once(fake)
    rt.publish_state_once(fake)
    states = fake.by_id("state")
    assert [s["seq"] for s in states] == [1, 2]
    assert states[0]["robot_id"] == RID


def test_tick_watchdog_once_flushes_safety_events(arm):
    rt, node = _runtime(arm.addr)
    node.dispatch("robot.estop", {"reason": "manual"})
    fake = FakeDoraNode()
    rt.tick_watchdog_once(fake)
    assert [e["kind"] for e in fake.by_id("safety_event")] == ["estop"]
    rt.tick_watchdog_once(fake)
    assert len(fake.by_id("safety_event")) == 1  # drained


def test_worker_threads_poll_and_stream_state(arm):
    rt, _ = _runtime(arm.addr)
    fake = FakeDoraNode()
    rt.start(fake)
    workers = list(rt._workers)
    try:
        assert _wait_for(lambda: any(s["arm_api"]["connected"] for s in fake.by_id("state")))
        assert _wait_for(lambda: len(fake.by_id("capabilities")) == 2)
    finally:
        rt.stop()
    assert len(workers) == 3 and not any(t.is_alive() for t in workers)
    assert any(r["cmd"] == "status" for r in arm.requests)
    assert fake.by_id("capabilities")[1]["arm"]["instance_id"] == arm.instance_id


# ---- motion verbs: the reply is sent when the motion ends ----


def _poll_until_answered(rt: MoveItArmRuntime, fake: FakeDoraNode) -> bool:
    def answered() -> bool:
        rt.poll_arm_once(fake)
        return bool(fake.by_id("cmd_response"))

    return _wait_for(answered)


def test_move_to_named_reply_waits_for_the_motion_end(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="r7"), fake)
    assert fake.by_id("cmd_response") == []
    (mid,) = arm.records
    rt.poll_arm_once(fake)
    assert fake.by_id("cmd_response") == []  # still moving
    arm.step(10.0)
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (True, "0", "r7")
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"
    assert resp["data"]["motion"]["motion_id"] == mid
    assert resp["data"]["joint_positions"] == READY
    rt.poll_arm_once(fake)
    assert len(fake.by_id("cmd_response")) == 1  # answered once


def test_aborted_motion_replies_vendor_error(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    arm.fail_next = "ik_no_solution"
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}), fake)
    assert fake.by_id("cmd_response") == []
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert resp["msg"] == "motion aborted: ik_no_solution"
    assert resp["request_id"] == "r1"


def test_motion_final_at_ack_still_replies(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(RELATIVE, {"dx": 0.0}, request_id="r1"), fake)
    (rec,) = arm.records.values()
    assert (rec["state"], rec["executed"]) == ("SUCCEEDED", False)  # final before any poll
    assert fake.by_id("cmd_response") == []
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["request_id"]) == (True, "r1")
    assert resp["data"]["motion"]["executed"] is False
    # Final at the ack, and by the next poll no longer the latest arm record: looked up.
    rt.on_event(_cmd_request(RELATIVE, {"dz": 0.0}, request_id="r2"), fake)
    assert arm.handle({"cmd": "move_relative", "dz": 0.0, "motion_id": "cli1"})["ok"]
    rt.poll_arm_once(fake)
    assert [(r["request_id"], r["ok"]) for r in fake.by_id("cmd_response")] == [
        ("r1", True), ("r2", True)]
    assert "motion" in [r["cmd"] for r in arm.requests]


def test_poll_between_ack_and_pending_registration_loses_no_reply(arm):
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    dispatch = node.dispatch

    def dispatch_then_poll(verb: str, params: dict[str, Any]) -> dict[str, Any]:
        out = dispatch(verb, params)
        rt.poll_arm_once(fake)  # the status worker runs before the reply is recorded as pending
        return out

    node.dispatch = dispatch_then_poll  # type: ignore[method-assign]
    rt.on_event(_cmd_request(RELATIVE, {"dx": 0.0}), fake)
    assert fake.by_id("cmd_response") == []
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["request_id"]) == (True, "r1")


def test_reply_deadline_stops_and_answers_bridge_timeout(arm, monkeypatch):
    monkeypatch.setenv("MOTION_REPLY_DEADLINE_S", "0.05")
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}), fake)
    assert _poll_until_answered(rt, fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "BRIDGE_TIMEOUT", "r1")
    assert "stop" in [r["cmd"] for r in arm.requests]
    (rec,) = arm.records.values()
    assert (rec["state"], rec["reason"]) == ("CANCELED", "user")
    assert node._guard.holder is None


def test_gripper_close_reply_carries_blocked(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    arm.gripper_blocks = True
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(GRIPPER_CLOSE, {}), fake)
    rt.poll_arm_once(fake)
    assert fake.by_id("cmd_response") == []
    arm.step(1.0)
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"]) == (True, "0")
    assert resp["data"]["motion"]["result"] == "blocked"


def test_restart_while_a_reply_waits_answers_at_once(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}), fake)
    rt.poll_arm_once(fake)
    arm.restart()
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert "arm_command restarted" in resp["msg"]


class _MovesUnanswered:
    """arm_api through a FakeArmApi that carries out move_named but never answers it."""

    def __init__(self, fake: FakeArmApi) -> None:
        self.fake = fake
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = int(self.sock.getsockname()[1])
        self._run = True
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        while self._run:
            try:
                raw, peer = self.sock.recvfrom(65536)
            except TimeoutError:
                continue
            except OSError:
                return
            req = json.loads(raw)
            reply = self.fake.handle(req)
            if req["cmd"] == "capabilities":
                reply["capabilities"]["ports"]["app"] = self.port
            if req["cmd"] != "move_named":
                self.sock.sendto(json.dumps(reply).encode(), peer)

    def close(self) -> None:
        self._run = False
        self._thread.join(timeout=2.0)
        self.sock.close()


def test_lost_acknowledgement_stops_that_motion(arm):
    deaf = _MovesUnanswered(arm)
    try:
        rt, node = _runtime(f"127.0.0.1:{deaf.port}", motion=True)
        resp = _call(rt, NAMED, {"name": "ready"})
    finally:
        deaf.close()
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert resp["data"]["arm_api_result"] == "unreachable"
    (mid,) = arm.records  # the move went through: arm_command started it
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")
    assert [(r["cmd"], r.get("motion_id")) for r in arm.requests] == [
        ("capabilities", None), ("move_named", mid), ("move_named", mid), ("stop", mid)]
    assert node._guard.holder is None


def test_refused_motion_answers_at_once(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    resp = _call(rt, NAMED, {"name": "nowhere"})
    assert (resp["ok"], resp["code"]) == (False, "INVALID_PARAMS")
    assert resp["data"] == {"arm_api_result": "refused", "arm_api_reason": "unknown_name"}


def test_status_worker_sends_the_deferred_reply():
    with FakeArmApi() as live:  # moves on its own
        rt, _ = _runtime(live.addr, motion=True)
        fake = FakeDoraNode()
        rt.start(fake)
        workers = list(rt._workers)
        try:
            rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="w1"), fake)
            assert _wait_for(lambda: bool(fake.by_id("cmd_response")))
        finally:
            rt.stop()
    assert not any(t.is_alive() for t in workers)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["request_id"]) == (True, "w1")
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"


# ---- safety: the deadman, a latch at the robot, release_control ----


def test_watchdog_deadman_cancels_the_motion_on_the_app_port(arm):
    rt, node = _runtime(arm.addr, heartbeat_timeout_ms=20, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready", "control_source": "a"}, request_id="d1"),
                fake)
    (mid,) = arm.records
    assert arm.records[mid]["state"] == "ACTIVE"

    def fired() -> bool:  # no heartbeat comes
        rt.tick_watchdog_once(fake)
        return bool(fake.by_id("safety_event"))

    assert _wait_for(fired)
    assert fake.by_id("safety_event") == [
        {"kind": "heartbeat_timeout", "robot_id": RID, "stop": "ok", "seq": 1}]
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")
    assert arm.latched is False  # a stop, not an e-stop
    stops = [r for r in arm.requests if r["cmd"] in ("stop", "estop")]
    assert [(r["cmd"], r.get("motion_id")) for r in stops] == [("stop", None)]
    assert fake.by_id("cmd_response") == []
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "VENDOR_ERROR", "d1")
    assert resp["msg"] == "motion canceled: heartbeat_timeout"
    assert node._guard.holder is None
    rt.publish_state_once(fake)
    state = fake.by_id("state")[-1]
    assert (state["estopped"], state["estop_reason"]) == (True, "heartbeat_timeout")
    resp = _call(rt, NAMED, {"name": "home"})
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert "node is estopped" in resp["msg"]


def test_estop_at_the_robot_shows_in_state_and_safety_events(arm):
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="e1"), fake)
    arm.operator("estop")
    rt.poll_arm_once(fake)
    rt.poll_arm_once(fake)
    rt.publish_state_once(fake)
    state = fake.by_id("state")[0]
    assert (state["estopped"], state["estop_reason"]) == (True, "arm_api:operator")
    assert state["arm_api"]["latched"] is True
    assert fake.by_id("safety_event") == [{"kind": "estop", "source": "arm_api", "robot_id": RID,
                                           "reason": "arm_api:operator", "seq": 1}]
    (resp,) = fake.by_id("cmd_response")
    assert (resp["request_id"], resp["msg"]) == ("e1", "motion canceled: estop")
    arm.operator("release")
    rt.poll_arm_once(fake)
    rt.publish_state_once(fake)
    assert fake.by_id("state")[1]["estopped"] is False
    assert node.is_estopped is False  # the node never latched
    assert len(fake.by_id("safety_event")) == 1
    arm.operator("estop")  # a new latch: a new event
    rt.poll_arm_once(fake)
    rt.publish_state_once(fake)
    assert len(fake.by_id("safety_event")) == 2
    assert "release" not in [r["cmd"] for r in arm.requests]


def test_release_control_by_the_holder_stops_its_motion_on_the_app_port(arm):
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready", "control_source": "a"}, request_id="m1"),
                fake)
    (mid,) = arm.records
    resp = _call(rt, "robot.release_control", {"control_source": "a"})
    assert (resp["ok"], resp["code"]) == (True, "0")
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")
    stops = [(r["cmd"], r.get("motion_id")) for r in arm.requests if r["cmd"] == "stop"]
    assert stops == [("stop", mid)]
    assert node._guard.holder is None and node._watchdog._armed is False
    rt.poll_arm_once(fake)
    (reply,) = fake.by_id("cmd_response")
    assert (reply["request_id"], reply["msg"]) == ("m1", "motion canceled: user")
    assert "release" not in [r["cmd"] for r in arm.requests]


# ---- a malformed request or a failing handler never ends the node ----

NOT_AN_OBJECT = ["x", 5, [1, 2], True, None]
STOP = "vendor.dora_moveit.arm.motion.stop"


def _send(rt: MoveItArmRuntime, verb: str, params: Any, request_id: str = "r1") -> Any:
    """One cmd_request whose params may be any JSON value; its cmd_response."""
    fake = FakeDoraNode()
    assert rt.on_event(_cmd_request(verb, params, request_id=request_id), fake) is True
    (resp,) = fake.by_id("cmd_response")
    return resp


@pytest.mark.parametrize("params", NOT_AN_OBJECT)
def test_estop_with_params_that_are_not_an_object_still_latches_and_sends_estop(arm, params):
    rt, node = _runtime(arm.addr, motion=True)
    resp = _send(rt, "robot.estop", params)
    assert (resp["ok"], resp["code"], resp["request_id"]) == (True, "0", "r1")
    assert (node.is_estopped, node.estop_reason) == (True, "unspecified")
    assert [r["cmd"] for r in arm.requests] == ["estop"]
    assert arm.latched is True


@pytest.mark.parametrize("params", NOT_AN_OBJECT)
def test_motion_stop_with_params_that_are_not_an_object_still_sends_stop(arm, params):
    rt, _ = _runtime(arm.addr, motion=True)
    resp = _send(rt, STOP, params)
    assert (resp["ok"], resp["code"]) == (True, "0")
    assert [r["cmd"] for r in arm.requests] == ["stop"]


@pytest.mark.parametrize("params", NOT_AN_OBJECT)
def test_other_verbs_with_params_that_are_not_an_object_are_invalid(arm, params):
    rt, node = _runtime(arm.addr, motion=True)
    resp = _send(rt, NAMED, params)
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "INVALID_PARAMS", "r1")
    assert arm.requests == [] and node._guard.holder is None
    assert _send(rt, "robot.heartbeat", {})["ok"] is True  # still serving


@pytest.mark.parametrize("params", ["x", 5, [1, 2], True, [], 0, False, ""])
def test_params_that_are_not_an_object_are_named_in_the_refusal(arm, params):
    rt, _ = _runtime(arm.addr)
    resp = _send(rt, "robot.heartbeat", params)
    assert (resp["ok"], resp["code"]) == (False, "INVALID_PARAMS")
    assert "params" in resp["msg"] and "object" in resp["msg"]


def test_null_params_are_no_params(arm):
    rt, _ = _runtime(arm.addr)
    assert _send(rt, "robot.heartbeat", None)["ok"] is True


def test_a_handler_error_answers_vendor_error_and_the_node_keeps_serving(arm):
    rt, node = _runtime(arm.addr)

    def broken() -> dict[str, Any]:
        raise RuntimeError("broken handler")

    node._verbs["robot.get_capabilities"] = broken
    resp = _send(rt, "robot.get_capabilities", {}, request_id="b1")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "VENDOR_ERROR", "b1")
    assert "broken handler" in resp["msg"]
    assert _send(rt, "robot.heartbeat", {})["ok"] is True


def test_an_error_while_sending_a_motion_frees_the_slot(arm):
    rt, node = _runtime(arm.addr, motion=True)
    bridge = node._bridge
    move = bridge.move

    def broken_move(cmd: str, **fields: Any) -> Any:
        raise RuntimeError("socket gone")

    bridge.move = broken_move  # type: ignore[method-assign]
    resp = _send(rt, NAMED, {"name": "ready", "control_source": "a"})
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    assert rt._pending == {} and node._motions == {} and node._guard.holder is None
    bridge.move = move  # type: ignore[method-assign]
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready", "control_source": "b"}), fake)
    assert fake.by_id("cmd_response") == [] and node._guard.holder == "b"  # taken again


def test_one_op_whose_outcome_raises_does_not_hold_up_the_others(arm, monkeypatch):
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="arm"), fake)
    rt.on_event(_cmd_request(GRIPPER_CLOSE, {}, request_id="grip"), fake)
    (arm_mid,) = [m for m, r in arm.records.items() if r["cmd"] == "move_named"]
    outcome = node.motion_outcome

    def raising_for_the_arm(motion_id: str) -> Any:
        if motion_id == arm_mid:
            raise RuntimeError("unreadable record")
        return outcome(motion_id)

    node.motion_outcome = raising_for_the_arm  # type: ignore[method-assign]
    arm.step(10.0)
    rt.poll_arm_once(fake)  # the arm's op comes first and raises
    assert [r["request_id"] for r in fake.by_id("cmd_response")] == ["grip"]
    monkeypatch.setenv("MOTION_REPLY_DEADLINE_S", "0.05")
    time.sleep(0.06)
    rt.poll_arm_once(fake)  # and it still reaches its deadline
    replies = {r["request_id"]: r for r in fake.by_id("cmd_response")}
    assert sorted(replies) == ["arm", "grip"]
    assert (replies["arm"]["ok"], replies["arm"]["code"]) == (False, "BRIDGE_TIMEOUT")
    assert node._motions == {} and rt._pending == {}


# ---- the node stopping: its unfinished motions are stopped ----


def test_runtime_stop_stops_the_unfinished_motion_and_answers_its_request(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.start(fake)
    try:
        rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="p1"), fake)
        (mid,) = arm.records
        assert arm.records[mid]["state"] == "ACTIVE"
    finally:
        rt.stop()
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")
    assert ("stop", mid) in [(r["cmd"], r.get("motion_id")) for r in arm.requests]
    (resp,) = [r for r in fake.by_id("cmd_response") if r["request_id"] == "p1"]
    assert (resp["ok"], resp["code"]) == (False, "VENDOR_ERROR")
    # the status worker may have seen the stop's result first; either way, one reply
    assert resp["msg"] in ("node stopping", "motion canceled: user")
    assert rt._pending == {}


def test_runtime_stop_with_nothing_unfinished_sends_nothing(arm):
    rt, _ = _runtime(arm.addr, motion=True)
    rt.stop()
    assert arm.requests == []


class _DoraNodeStub(FakeDoraNode):
    """What ``dora.Node()`` gives main(): the events to iterate, then the end of the stream (or
    an error). ``closed``: send_output fails from dora's STOP on."""

    def __init__(self, events: list[Any], error: BaseException | None = None,
                 closed: bool = False) -> None:
        super().__init__()
        self._events, self._error, self._close_on_stop = events, error, closed
        self.closed = False

    def __iter__(self) -> Iterator[Any]:
        for event in self._events:
            if event.get("type") == "STOP":
                self.closed = self._close_on_stop
            yield event
        if self._error is not None:
            raise self._error

    def send_output(self, output_id: str, data: Any) -> None:
        if self.closed:
            raise RuntimeError("the dataflow has stopped")
        super().send_output(output_id, data)


def _run_main(monkeypatch: pytest.MonkeyPatch, arm: FakeArmApi, stub: _DoraNodeStub) -> None:
    import sys
    import types

    from moveit_arm_node import runtime as runtime_module

    dora = types.ModuleType("dora")
    dora.Node = lambda: stub  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "dora", dora)
    monkeypatch.setenv("ROBOT_ID", RID)
    monkeypatch.setenv("DORA_MOVEIT_ARM_API", arm.addr)
    for name in ("ARM_API_OPERATOR_PORT", "DORA_MOVEIT_ARM_API_TIMEOUT_S", "HEARTBEAT_TIMEOUT_MS"):
        monkeypatch.delenv(name, raising=False)
    assert runtime_module.main() == 0


@pytest.mark.parametrize("closed", [False, True])
def test_main_stops_the_unfinished_motion_on_dora_stop(arm, monkeypatch, closed):
    stub = _DoraNodeStub([_cmd_request(NAMED, {"name": "ready"}, request_id="m1"),
                          {"type": "STOP"}], closed=closed)
    _run_main(monkeypatch, arm, stub)
    (mid,) = arm.records
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")
    replies = [r for r in stub.by_id("cmd_response") if r["request_id"] == "m1"]
    assert len(replies) == (0 if closed else 1)  # a reply that cannot be sent does not matter


def test_main_stops_the_unfinished_motion_when_an_error_ends_the_loop(arm, monkeypatch):
    stub = _DoraNodeStub([_cmd_request(NAMED, {"name": "ready"}, request_id="m1")],
                         error=RuntimeError("event stream broken"))
    with pytest.raises(RuntimeError, match="event stream broken"):
        _run_main(monkeypatch, arm, stub)
    (mid,) = arm.records
    assert (arm.records[mid]["state"], arm.records[mid]["reason"]) == ("CANCELED", "user")


def test_safety_events_from_two_workers_go_out_in_seq_order(arm):
    rt, node = _runtime(arm.addr)
    emitting, go_on = threading.Event(), threading.Event()

    class SlowDoraNode(FakeDoraNode):
        def send_output(self, output_id: str, data: Any) -> None:
            if output_id == "safety_event" and not emitting.is_set():
                emitting.set()
                go_on.wait(2.0)  # the state worker is still sending what it drained
            super().send_output(output_id, data)

    out = SlowDoraNode()
    for reason in ("a", "b"):
        node._queue_safety_event({"kind": "estop", "robot_id": RID, "reason": reason})
    state_worker = threading.Thread(target=rt.publish_state_once, args=(out,))
    state_worker.start()
    assert emitting.wait(2.0)
    node._queue_safety_event({"kind": "estop", "robot_id": RID, "reason": "c"})
    watchdog_worker = threading.Thread(target=rt.tick_watchdog_once, args=(out,))
    watchdog_worker.start()
    time.sleep(0.05)  # time for the watchdog worker to send its event, were it not held back
    go_on.set()
    state_worker.join(2.0)
    watchdog_worker.join(2.0)
    assert [(e["seq"], e["reason"]) for e in out.by_id("safety_event")] == [
        (1, "a"), (2, "b"), (3, "c")]


def test_the_deadline_answers_bridge_timeout_even_when_its_stop_fails(arm, monkeypatch):
    monkeypatch.setenv("MOTION_REPLY_DEADLINE_S", "0.05")
    rt, node = _runtime(arm.addr, motion=True)
    fake = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="t1"), fake)

    def broken_stop(**_kw: Any) -> Any:
        raise RuntimeError("socket gone")

    node._bridge.stop = broken_stop  # type: ignore[method-assign]
    time.sleep(0.06)
    rt.poll_arm_once(fake)
    (resp,) = fake.by_id("cmd_response")
    assert (resp["ok"], resp["code"], resp["request_id"]) == (False, "BRIDGE_TIMEOUT", "t1")
    assert "stop failed" in resp["msg"]
    assert node._motions == {} and node._guard.holder is None and rt._pending == {}
