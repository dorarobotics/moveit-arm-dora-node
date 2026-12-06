from __future__ import annotations

import json
import socket

from moveit_arm_node.fake_arm_api import READY, FakeArmApi


def _send(fake: FakeArmApi, **req):
    return fake.handle(req)


def test_capabilities_shape():
    fake = FakeArmApi()
    caps = fake.handle({"cmd": "capabilities", "id": "c1"})["capabilities"]
    assert (caps["api"], caps["version"]) == ("arm_api", "1.0")
    assert caps["resources"] == ["arm", "gripper"] and caps["end_effector"] == {"kind": "gripper"}
    assert caps["commands"]["release"]["ports"] == ["operator"]
    assert caps["ports"] == {"operator": 19988, "app": fake.port}
    assert caps["chains"][0]["named_poses"] == ["home", "ready", "safe"]
    assert {"instance_id", "description_sha256", "tolerances", "frames", "units", "limits"} <= set(caps)


def test_without_gripper_no_gripper_commands():
    caps = FakeArmApi(gripper=False).handle({"cmd": "capabilities"})["capabilities"]
    assert caps["resources"] == ["arm"] and caps["end_effector"] is None
    assert not [c for c in caps["commands"] if c.startswith("gripper")]


def test_move_named_ack_then_succeeded():
    fake = FakeArmApi(auto_step=False)
    ack = _send(fake, cmd="move_named", id="r1", name="ready", motion_id="m1")
    assert ack["ok"] and ack["motion_id"] == "m1" and ack["v"] == 1 and ack["id"] == "r1"
    assert fake.records["m1"]["state"] == "ACTIVE"
    fake.step(5.0)
    rec = fake.records["m1"]
    assert rec["state"] == "SUCCEEDED" and rec["executed"] is True and fake.joints == READY
    assert _send(fake, cmd="motion", motion_id="m1")["motion"]["state"] == "SUCCEEDED"


def test_motion_id_defaults_to_request_id():
    fake = FakeArmApi(auto_step=False)
    assert _send(fake, cmd="move_named", id="r7", name="home")["motion_id"] == "r7"


def test_check_order():
    fake = FakeArmApi(auto_step=False)
    assert _send(fake, cmd="release")["result"] == "not_allowed"
    fake.gate_fresh = False
    assert _send(fake, cmd="move_named", name="home")["result"] == "gate_unknown"
    fake.gate_fresh = True
    fake.operator("estop")
    assert _send(fake, cmd="move_named", name="home")["result"] == "estop_active"
    fake.operator("release")
    assert _send(fake, cmd="move_named", name="ready", motion_id="a")["ok"]
    assert _send(fake, cmd="move_named", name="home", motion_id="a")["result"] == "busy"
    fake.step(5.0)
    dup = _send(fake, cmd="move_named", name="home", motion_id="a")
    assert (dup["result"], dup["reason"]) == ("refused", "duplicate_motion_id")
    assert _send(fake, cmd="move_named", name="nope")["reason"] == "unknown_name"
    assert _send(fake, cmd="move_joints", positions=[3.0, 0, 0, 0])["reason"] == "limits"
    assert _send(fake, cmd="move_relative", dz=0.2)["reason"] == "step_too_long"
    assert _send(fake, cmd="move_joints", positions=[0.0])["reason"] == "bad_params"
    bare = FakeArmApi(gripper=False)
    assert _send(bare, cmd="gripper_open")["reason"] == "no_end_effector"


def test_stop_cancels_and_scoped_stop_is_not_active():
    fake = FakeArmApi(auto_step=False)
    _send(fake, cmd="move_named", name="ready", motion_id="m1")
    assert _send(fake, cmd="stop", motion_id="old")["result"] == "not_active"
    assert _send(fake, cmd="stop")["ok"]
    rec = fake.records["m1"]
    assert (rec["state"], rec["reason"]) == ("CANCELED", "user")
    assert _send(fake, cmd="status")["status"]["gate"]["stop"]["state"] == "confirmed"


def test_estop_latches_until_operator_release():
    fake = FakeArmApi(auto_step=False)
    _send(fake, cmd="move_named", name="ready", motion_id="m1")
    assert _send(fake, cmd="estop", reason="test")["ok"]
    assert fake.latched and fake.records["m1"]["reason"] == "estop"
    assert _send(fake, cmd="release")["result"] == "not_allowed" and fake.latched
    fake.operator("release")
    assert not fake.latched


def test_plan_only_does_not_move():
    fake = FakeArmApi(auto_step=False)
    before = list(fake.joints)
    _send(fake, cmd="move_named", name="ready", plan_only=True, motion_id="p1")
    rec = fake.records["p1"]
    assert rec["state"] == "SUCCEEDED" and rec["executed"] is False
    assert rec["plan"]["final_joints"] == READY and fake.joints == before


def test_pose_and_relative_move_the_tool_point():
    fake = FakeArmApi(auto_step=False)
    _send(fake, cmd="move_pose", position=[0.4, 0.1, 0.3], motion_id="p")
    fake.step(0.6)
    assert fake.records["p"]["state"] == "SUCCEEDED"
    _send(fake, cmd="move_relative", dz=0.05, motion_id="r")
    fake.step(0.6)
    pos = _send(fake, cmd="status")["status"]["tool_pose"]["position"]
    assert [round(v, 6) for v in pos] == [0.4, 0.1, 0.35]


def test_gripper_close_can_end_blocked():
    fake = FakeArmApi(auto_step=False)
    fake.gripper_blocks = True
    assert _send(fake, cmd="gripper_close", motion_id="g1")["ok"]
    fake.step(1.0)
    rec = fake.records["g1"]
    assert rec["state"] == "SUCCEEDED" and rec["result"] == "blocked"


def test_fail_next_aborts_with_reason():
    fake = FakeArmApi(auto_step=False)
    fake.fail_next = "ik_no_solution"
    assert _send(fake, cmd="move_pose", position=[1, 1, 1], motion_id="f1")["ok"]
    rec = fake.records["f1"]
    assert (rec["state"], rec["reason"]) == ("ABORTED", "ik_no_solution")
    assert fake.fail_next is None


def test_restart_forgets_history():
    fake = FakeArmApi(auto_step=False)
    old = fake.instance_id
    _send(fake, cmd="move_named", name="home", motion_id="m1")
    fake.restart()
    assert fake.instance_id != old
    assert _send(fake, cmd="motion", motion_id="m1")["result"] == "not_found"


def test_history_keeps_32_records():
    fake = FakeArmApi(auto_step=False)
    for i in range(40):
        _send(fake, cmd="move_named", name="home", plan_only=True, motion_id=f"h{i}")
    assert len(fake.records) == 32 and "h0" not in fake.records and "h39" in fake.records


def test_garbage_is_a_bad_request():
    fake = FakeArmApi()
    assert fake.handle_raw(b"nope")["result"] == "bad_request"
    assert fake.handle_raw(b'{"cmd": "move_named"}')["result"] == "bad_request"
    assert fake.handle_raw(b'{"cmd": "status", "id": "bad id"}')["id"] is None


def test_serves_udp():
    with FakeArmApi() as fake:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(2.0)
        s.sendto(json.dumps({"cmd": "status", "id": "u1"}).encode(), ("127.0.0.1", fake.port))
        reply = json.loads(s.recvfrom(65536)[0])
        s.close()
    assert reply["ok"] and reply["id"] == "u1" and reply["status"]["robot"] == "fake_arm"


def test_default_motion_ids_follow_the_clock(monkeypatch):
    from moveit_arm_node import fake_arm_api

    monkeypatch.setattr(fake_arm_api.time, "time", lambda: 1796000000.123)
    fake = FakeArmApi(auto_step=False)
    first = _send(fake, cmd="move_named", name="home", plan_only=True)["motion_id"]
    second = _send(fake, cmd="move_named", name="home", plan_only=True)["motion_id"]
    assert first == f"m{1796000000123 % 10**8}" and second == f"{first}-2"
    third = _send(fake, cmd="move_named", name="home", plan_only=True)["motion_id"]
    assert third == f"{first}-3"


def test_refused_motion_does_not_use_up_an_id(monkeypatch):
    from moveit_arm_node import fake_arm_api

    monkeypatch.setattr(fake_arm_api.time, "time", lambda: 1796000000.123)
    fake = FakeArmApi(auto_step=False)
    assert _send(fake, cmd="move_named", name="nope")["result"] == "refused"
    assert _send(fake, cmd="move_named", name="home", plan_only=True)["motion_id"] == \
        f"m{1796000000123 % 10**8}"


def _padded(size: int) -> bytes:
    base = {"cmd": "estop", "pad": ""}
    return json.dumps(base).encode().replace(b'""', b'"' + b"x" * (size - len(json.dumps(base))) + b'"')


def test_oversize_datagram_is_a_bad_request_with_no_effect():
    fake = FakeArmApi()
    raw = _padded(4097)
    assert len(raw) == 4097
    assert fake.handle_raw(raw)["result"] == "bad_request"
    assert not fake.latched and fake.requests == []


def test_datagram_of_4096_bytes_is_parsed():
    fake = FakeArmApi()
    raw = _padded(4096)
    assert len(raw) == 4096
    assert fake.handle_raw(raw)["ok"] and fake.latched


def test_the_request_log_is_bounded():
    from moveit_arm_node.fake_arm_api import MAX_REQUESTS

    fake = FakeArmApi()
    try:
        assert fake.max_requests == MAX_REQUESTS == 10000
        fake.max_requests = 3
        for i in range(5):
            _send(fake, cmd="status", id=f"r{i}")
        assert isinstance(fake.requests, list)  # tests compare it with lists
        assert [r["id"] for r in fake.requests] == ["r2", "r3", "r4"]  # the latest are kept
    finally:
        fake.stop()
