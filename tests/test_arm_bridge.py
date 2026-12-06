from __future__ import annotations

import json
import socket
import threading
from collections.abc import Iterator

import pytest

from moveit_arm_node.arm_api import ArmApiClient
from moveit_arm_node.arm_bridge import (
    FRESH_S,
    GRIPPER_CMDS,
    MOTION_CMDS,
    REFUSED_PORT,
    UNREACHABLE,
    UNSUPPORTED,
    ArmReply,
    ArmView,
    DoraMoveitArmBridge,
)
from moveit_arm_node.fake_arm_api import FakeArmApi


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def fake() -> Iterator[FakeArmApi]:
    f = FakeArmApi(auto_step=False).start()
    yield f
    f.stop()


def _bridge(fake: FakeArmApi, clock: Clock | None = None) -> DoraMoveitArmBridge:
    return DoraMoveitArmBridge(ArmApiClient(fake.addr, timeout_s=0.5), clock or Clock())


def _cmds(fake: FakeArmApi) -> list[str]:
    return [r["cmd"] for r in fake.requests]


class OddServer:
    """Answers through a FakeArmApi but drops the first reply to chosen commands."""

    def __init__(self, fake: FakeArmApi, drop_first: tuple[str, ...]) -> None:
        self.fake, self.drop = fake, set(drop_first)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = int(self.sock.getsockname()[1])
        self.report_app = self.port
        self.lose: set[str] = set()  # commands whose first request never reaches the fake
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
            if req["cmd"] in self.lose:
                self.lose.discard(req["cmd"])
                continue
            reply = self.fake.handle(req)
            if req["cmd"] == "capabilities":
                reply["capabilities"]["ports"]["app"] = self.report_app
            if req["cmd"] in self.drop:
                self.drop.discard(req["cmd"])
                continue
            self.sock.sendto(json.dumps(reply).encode(), peer)

    def close(self) -> None:
        self._run = False
        self._thread.join(timeout=2.0)
        self.sock.close()


@pytest.fixture
def odd(fake: FakeArmApi) -> Iterator[list[OddServer]]:
    made: list[OddServer] = []
    yield made
    for o in made:
        o.close()


def _odd_bridge(fake: FakeArmApi, odd: list[OddServer], *drop: str) -> DoraMoveitArmBridge:
    srv = OddServer(fake, drop)
    odd.append(srv)
    return DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{srv.port}", timeout_s=0.3), Clock())


def test_view_before_any_poll(fake):
    v = _bridge(fake).view()
    assert v.connected is False and v.error is None and v.status is None
    assert v.age_s is None and v.capabilities is None
    assert fake.requests == []


def test_poll_reads_capabilities_first_then_status(fake):
    b = _bridge(fake)
    b.poll()
    assert _cmds(fake) == ["capabilities", "status"]
    v = b.view()
    assert v.connected and v.error is None
    assert v.capabilities["robot"] == "fake_arm" and v.part("gate") is not None
    b.poll()
    assert _cmds(fake) == ["capabilities", "status", "status"]
    s = v.summary()
    assert s["connected"] is True and s["robot"] == "fake_arm" and s["latched"] is False
    assert s["instance_id"] == fake.instance_id and s["stale"] == []


def test_capabilities_reread_when_instance_changes(fake):
    b = _bridge(fake)
    b.poll()
    old = fake.instance_id
    fake.restart()
    b.poll()
    assert fake.instance_id != old
    assert b.view().capabilities["instance_id"] == fake.instance_id
    assert _cmds(fake).count("capabilities") == 2


def test_failed_poll_disconnects_but_keeps_the_last_status(fake):
    clock = Clock()
    b = _bridge(fake, clock)
    b.poll()
    clock.t += 1.0
    assert b.view().age_s == pytest.approx(1.0) and b.view().connected
    fake.stop()
    b.poll()
    v = b.view()
    assert v.error and not v.connected and v.status is not None
    assert v.summary()["connected"] is False and v.summary()["error"]
    clock.t += FRESH_S + 1
    assert b.view().age_s == pytest.approx(FRESH_S + 2.0)


def test_poll_recovers_after_a_transient_failure(fake):
    b = _bridge(fake)
    b.poll()
    b._client.port = 1  # nothing listens
    b.poll()
    assert b.view().error
    b._client.port = fake.port
    b.poll()
    assert b.view().error is None and b.view().connected


def test_stale_view_is_not_connected(fake):
    clock = Clock()
    b = _bridge(fake, clock)
    b.poll()
    clock.t += FRESH_S + 0.1
    assert not b.view().connected
    assert "old" in b.view().summary()["error"]


def test_operator_port_is_refused_and_nothing_more_is_sent(fake):
    fake.operator_port = fake.port
    b = _bridge(fake)
    b.poll()
    assert b.view().error and not b.view().connected
    assert b.view().capabilities is None
    r = b.move("move_named", name="home")
    assert (r.ok, r.result) == (False, REFUSED_PORT)
    assert b.stop().result == REFUSED_PORT and b.estop("x").result == REFUSED_PORT
    assert b.lookup("m1").result == REFUSED_PORT
    b.poll()
    assert _cmds(fake) == ["capabilities"]


def test_app_port_that_is_not_the_clients_is_refused(fake, odd):
    b = _odd_bridge(fake, odd)
    odd[0].report_app = fake.port  # capabilities say the app port is another one
    b.poll()
    assert "app port" in (b.view().error or "")
    assert b.move("move_named", name="home").result == REFUSED_PORT
    assert _cmds(fake) == ["capabilities"]


def test_app_port_off_is_refused(fake):
    fake.app_port_off = True
    b = _bridge(fake)
    b.poll()
    assert "app port is off" in (b.view().error or "")
    assert b.move("gripper_open").result == REFUSED_PORT


def test_unsupported_version_is_refused(fake):
    fake.version = "2.0"
    b = _bridge(fake)
    b.poll()
    assert b.view().error
    assert b.move("move_named", name="home").result == UNSUPPORTED
    assert _cmds(fake) == ["capabilities"]


def test_role_failure_is_permanent_even_if_the_server_is_fixed(fake):
    fake.app_port_off = True
    b = _bridge(fake)
    b.poll()
    fake.app_port_off = False
    b.poll()
    assert b.view().error and _cmds(fake) == ["capabilities"]


def test_old_capabilities_are_forgotten_as_soon_as_the_instance_changes(fake, odd):
    b = _odd_bridge(fake, odd)
    b.poll()
    assert b.view().capabilities is not None
    fake.restart()
    odd[0].drop.add("capabilities")  # the re-read after the restart gets no reply
    b.poll()
    assert b.view().capabilities is None and b.view().error
    fake.operator_port = odd[0].port  # the restarted app reports the client's port as operator
    r = b.move("move_named", name="home")
    assert (r.ok, r.result) == (False, REFUSED_PORT)  # role-checked before any motion
    assert "move_named" not in _cmds(fake)
    assert _cmds(fake) == ["capabilities", "status", "status", "capabilities", "capabilities"]


def test_a_restart_that_fails_the_port_check_drops_the_capabilities(fake):
    b = _bridge(fake)
    b.poll()
    assert b.view().capabilities is not None
    fake.operator_port = fake.port  # the restarted app reports this port as its operator port
    fake.restart()
    b.poll()
    v = b.view()
    assert v.capabilities is None
    assert "operator port" in (v.error or "") and not v.connected
    assert b.move("move_named", name="home").result == REFUSED_PORT
    assert b.estop("x").result == REFUSED_PORT
    b.poll()
    assert _cmds(fake) == ["capabilities", "status", "status", "capabilities"]


def test_move_reads_capabilities_on_demand_and_sends_a_motion_id(fake):
    b = _bridge(fake)
    r = b.move("move_named", name="ready")
    assert r.ok and r.motion_id
    assert _cmds(fake) == ["capabilities", "move_named"]
    assert fake.requests[1]["motion_id"] == r.motion_id
    b.poll()
    assert b.view().record(r.motion_id)["state"] == "ACTIVE"
    assert b.lookup(r.motion_id).motion["motion_id"] == r.motion_id


def test_move_keeps_a_given_motion_id_and_rejects_other_cmds(fake):
    b = _bridge(fake)
    assert b.move("move_named", name="home", motion_id="mine").motion_id == "mine"
    with pytest.raises(ValueError):
        b.move("release")
    assert "release" not in _cmds(fake)


def test_move_unreachable(fake):
    b = _bridge(fake)
    fake.stop()
    r = b.move("move_named", name="home")
    assert (r.ok, r.result) == (False, UNREACHABLE) and r.reason


def test_lost_ack_is_resent_with_the_same_motion_id_and_adopted(fake, odd):
    b = _odd_bridge(fake, odd, "move_named")
    r = b.move("move_named", name="ready")
    assert r.ok and r.reason == "adopted" and r.motion and r.motion["state"] == "ACTIVE"
    moves = [q for q in fake.requests if q["cmd"] == "move_named"]
    assert len(moves) == 2 and moves[0]["motion_id"] == moves[1]["motion_id"] == r.motion_id
    assert _cmds(fake).count("motion") == 1


def test_lost_request_is_resent_and_is_a_plain_ok(fake, odd):
    b = _odd_bridge(fake, odd)
    b.poll()
    odd[0].lose.add("move_named")
    r = b.move("move_named", name="ready")
    assert r.ok and r.reason == "" and "motion" not in _cmds(fake)
    assert [q["cmd"] for q in fake.requests].count("move_named") == 1


def test_busy_after_retry_without_a_record_is_not_adopted(fake, odd):
    other = fake.handle({"cmd": "move_named", "name": "ready", "motion_id": "other"})
    assert other["ok"]
    b = _odd_bridge(fake, odd, "move_named")
    r = b.move("move_named", name="home")
    assert not r.ok and r.result == "busy"


def test_stop_and_estop_retried_once_when_unreachable(fake, odd):
    b = _odd_bridge(fake, odd, "stop", "estop")
    assert b.stop().ok and _cmds(fake).count("stop") == 2
    assert b.estop("test").ok and _cmds(fake).count("estop") == 2
    assert [q["reason"] for q in fake.requests if q["cmd"] == "estop"] == ["test", "test"]
    assert fake.latched


def test_stop_names_a_motion_only_when_given_one(fake):
    b = _bridge(fake)
    assert b.move("move_named", name="ready", motion_id="m1").ok
    assert b.stop(motion_id="x").result == "not_active"
    assert fake.records["m1"]["state"] == "ACTIVE"
    assert b.stop(motion_id="m1").ok
    assert (fake.records["m1"]["state"], fake.records["m1"]["reason"]) == ("CANCELED", "user")
    assert b.stop().ok
    stops = [q for q in fake.requests if q["cmd"] == "stop"]
    assert [q.get("motion_id") for q in stops] == ["x", "m1", None]
    assert "motion_id" not in stops[2]  # a bare stop: no field at all, not null


def test_stop_naming_an_active_motion_holds_arm_and_gripper(fake):
    # arm_api's stop with a motion_id is a guard, not a per-motion stop: while that motion is
    # active, every active motion ends.
    b = _bridge(fake)
    assert b.move("move_named", name="ready", motion_id="m1").ok
    assert b.move("gripper_close", motion_id="g1").ok
    assert b.stop(motion_id="m1").ok
    assert [fake.records[m]["state"] for m in ("m1", "g1")] == ["CANCELED", "CANCELED"]


def test_stop_with_a_motion_id_is_retried_with_it(fake, odd):
    b = _odd_bridge(fake, odd, "stop")
    b.stop(motion_id="m1")
    assert [q.get("motion_id") for q in fake.requests if q["cmd"] == "stop"] == ["m1", "m1"]


def test_silent_bridge_sends_no_stop_for_a_motion(fake):
    fake.operator_port = fake.port
    b = _bridge(fake)
    b.poll()
    assert b.stop(motion_id="m1").result == REFUSED_PORT
    assert _cmds(fake) == ["capabilities"]


def test_stop_unreachable_gives_unreachable(fake):
    b = _bridge(fake)
    b.poll()
    fake.stop()
    r = b.stop()
    assert (r.ok, r.result) == (False, UNREACHABLE)


def test_reply_parsing():
    r = ArmReply.from_api({"result": "refused", "reason": "limits", "ok": False, "extra": 1})
    assert (r.ok, r.result, r.reason, r.motion_id, r.motion) == (False, "refused", "limits", None, None)
    r = ArmReply.from_api({"ok": True, "result": "ok", "motion_id": "m", "motion": {"state": "ACTIVE"}})
    assert r.ok and r.reason == "" and r.motion_id == "m" and r.motion == {"state": "ACTIVE"}
    u = ArmReply.unreachable("no")
    assert (u.ok, u.result, u.reason) == (False, UNREACHABLE, "no")


def test_record_finds_arm_and_gripper_motions():
    status = {"motion": {"motion_id": "a", "state": "ACTIVE"}, "gripper_motion": {"motion_id": "g"}}
    v = ArmView(status=status, age_s=0.0, error=None, capabilities={})
    assert v.record("a")["state"] == "ACTIVE" and v.record("g") == {"motion_id": "g"}
    assert v.record("zz") is None and ArmView(None, None, None, None).record("a") is None


def test_command_constants():
    assert MOTION_CMDS == ("move_named", "move_joints", "move_pose", "move_relative")
    assert GRIPPER_CMDS == ("gripper", "gripper_open", "gripper_close")


def test_a_move_that_never_went_out_says_so(fake):
    b = _bridge(fake)
    fake.stop()  # no capabilities yet, and none to be had: the move is never sent
    r = b.move("move_named", name="home")
    assert (r.ok, r.result, r.sent) == (False, UNREACHABLE, False)


def test_a_move_without_a_reply_may_have_gone_out(fake, odd):
    b = _odd_bridge(fake, odd)
    b.poll()  # capabilities read
    odd[0].lose = {"move_named"}
    odd[0].drop = {"move_named"}  # the resend reaches the fake, but its reply is lost
    r = b.move("move_named", name="home")
    assert (r.ok, r.result, r.sent) == (False, UNREACHABLE, True)


def test_a_silent_bridge_sends_nothing_and_says_so(fake):
    fake.operator_port = fake.port
    b = _bridge(fake)
    b.poll()
    assert b.move("move_named", name="home").sent is False
    assert b.stop().sent is False
