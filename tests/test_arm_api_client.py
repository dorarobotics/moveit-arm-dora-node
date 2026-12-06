"""The arm_api client against the toy server (never the default address: no test sends to 9988/9989)."""
from __future__ import annotations

import json
import socket
import threading
import time
from collections.abc import Iterator

import pytest

from moveit_arm_node.arm_api import (
    DEFAULT_ADDR,
    TERMINAL_STATES,
    ArmApiClient,
    ArmApiError,
    parse_addr,
)
from moveit_arm_node.fake_arm_api import FakeArmApi


@pytest.fixture
def fake() -> Iterator[FakeArmApi]:
    f = FakeArmApi().start()
    try:
        yield f
    finally:
        f.stop()


@pytest.fixture
def client(fake: FakeArmApi) -> ArmApiClient:
    return ArmApiClient(fake.addr, timeout_s=2.0)


def _without_ids(fake: FakeArmApi) -> list[dict]:
    return [{k: v for k, v in r.items() if k != "id"} for r in fake.requests]


def test_constants():
    assert DEFAULT_ADDR == "127.0.0.1:9989"
    assert TERMINAL_STATES == {"SUCCEEDED", "ABORTED", "CANCELED"}


def test_parse_addr():
    assert parse_addr("127.0.0.1:9989") == ("127.0.0.1", 9989)
    assert parse_addr(" localhost:5 ") == ("localhost", 5)
    for bad in ("10.0.0.2:9989", "127.0.0.1", "127.0.0.1:0", "127.0.0.1:70000", "127.0.0.1:x", ":9989"):
        with pytest.raises(ValueError):
            parse_addr(bad)


def test_parse_addr_takes_only_ipv4_loopback_or_localhost():
    # The client's socket is IPv4: an IPv6 loopback would pass a loopback check, then never connect.
    assert parse_addr("127.0.0.2:19989") == ("127.0.0.2", 19989)
    assert parse_addr("127.255.255.254:19989") == ("127.255.255.254", 19989)
    for bad in ("::1:19989", "[::1]:19989", "::ffff:127.0.0.1:19989", "0.0.0.0:19989",
                "example.com:19989", "localhost.example.com:19989"):
        with pytest.raises(ValueError, match="loopback"):
            parse_addr(bad)


def test_client_attributes(fake):
    c = ArmApiClient(fake.addr)
    assert (c.host, c.port, c.addr) == ("127.0.0.1", fake.port, fake.addr)


def test_commands_against_the_fake(client):
    reply = client.move_named("ready")
    assert reply["ok"] is True and reply["motion_id"]
    assert client.status()["joints"]["names"] == ["j1", "j2", "j3", "j4"]
    assert client.capabilities()["api"] == "arm_api"
    assert client.motion(reply["motion_id"])["motion"]["motion_id"] == reply["motion_id"]
    assert client.stop()["ok"] is True
    assert client.estop("test")["ok"] is True
    assert client.status()["gate"]["latched"] is True


def test_fields_sent(fake, client):
    client.move_pose([1, 2, 3], [0, 0, 0, 1])
    client.move_relative(dz=0.02, motion_id="r")
    client.move_joints([0.1, 0.2])
    client.move_joints(joints={"j1": 0.1}, plan_only=True)
    client.move_named("home", plan_only=True)
    client.gripper(0.5, effort=0.2)
    client.gripper_open()
    client.gripper_close(effort=0.3)
    client.stop("m1")
    client.estop("why")
    client.motion("m1")
    assert _without_ids(fake) == [
        {"cmd": "move_pose", "position": [1, 2, 3], "orientation": [0, 0, 0, 1]},
        {"cmd": "move_relative", "dx": 0.0, "dy": 0.0, "dz": 0.02, "motion_id": "r"},
        {"cmd": "move_joints", "positions": [0.1, 0.2]},
        {"cmd": "move_joints", "joints": {"j1": 0.1}, "plan_only": True},
        {"cmd": "move_named", "name": "home", "plan_only": True},
        {"cmd": "gripper", "position": 0.5, "effort": 0.2},
        {"cmd": "gripper_open"},
        {"cmd": "gripper_close", "effort": 0.3},
        {"cmd": "stop", "motion_id": "m1"},
        {"cmd": "estop", "reason": "why"},
        {"cmd": "motion", "motion_id": "m1"},
    ]


def test_move_joints_needs_exactly_one_form(fake, client):
    with pytest.raises(ValueError):
        client.move_joints()
    with pytest.raises(ValueError):
        client.move_joints([0.0], {"j1": 0.0})
    assert fake.requests == []


def test_non_finite_numbers_refused_before_sending(fake, client):
    nan, inf = float("nan"), float("inf")
    calls = [
        lambda: client.move_pose([nan, 0, 0]),
        lambda: client.move_pose([0, 0, 0], [0, 0, 0, inf]),
        lambda: client.move_relative(dx=inf),
        lambda: client.move_joints([0.0, nan]),
        lambda: client.move_joints(joints={"j1": inf}),
        lambda: client.gripper(nan),
        lambda: client.gripper_open(effort=inf),
        lambda: client.request("status", x=nan),
    ]
    for call in calls:
        with pytest.raises(ValueError):
            call()
    assert fake.requests == []


def test_release_is_never_sent(fake, client):
    with pytest.raises(ValueError):
        client.request("release")
    assert not hasattr(ArmApiClient, "release")
    assert fake.requests == []


def _odd_server(replies: list[bytes]) -> tuple[socket.socket, threading.Thread]:
    """Answers the first datagram with raw ``replies``, where ``{id}`` is the request id."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(3.0)

    def run() -> None:
        try:
            data, peer = sock.recvfrom(65536)
        except OSError:
            return
        rid = json.loads(data)["id"]
        for r in replies:
            sock.sendto(r.replace(b"{id}", rid.encode()), peer)

    t = threading.Thread(target=run, daemon=True)
    t.start()
    return sock, t


def _client_of(sock: socket.socket, timeout_s: float = 1.0) -> ArmApiClient:
    return ArmApiClient(f"127.0.0.1:{sock.getsockname()[1]}", timeout_s=timeout_s)


def test_replies_for_other_requests_are_skipped():
    sock, t = _odd_server([b'{"id": "other", "ok": false}', b'{"id": "{id}", "ok": true, "n": 2}'])
    try:
        assert _client_of(sock).request("status")["n"] == 2
    finally:
        t.join()
        sock.close()


def test_reply_with_null_id_is_accepted():
    sock, t = _odd_server([b'{"id": null, "ok": false, "result": "bad_request"}'])
    try:
        assert _client_of(sock).request("status")["result"] == "bad_request"
    finally:
        t.join()
        sock.close()


def test_reply_that_is_not_an_object_raises():
    for body in (b"not json", b"[1, 2]"):
        sock, t = _odd_server([body])
        try:
            with pytest.raises(ArmApiError):
                _client_of(sock).request("status")
        finally:
            t.join()
            sock.close()


def test_no_reply_times_out():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    try:
        t0 = time.monotonic()
        with pytest.raises(ArmApiError, match="no reply"):
            _client_of(sock, 0.2).request("status")
        assert time.monotonic() - t0 < 0.5
    finally:
        sock.close()


def test_nothing_listening_fails_at_once():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    t0 = time.monotonic()
    with pytest.raises(ArmApiError):
        ArmApiClient(f"127.0.0.1:{port}", timeout_s=2.0).request("status")
    assert time.monotonic() - t0 < 0.4


def test_capabilities_and_status_raise_unless_ok(fake, client):
    fake.gate_fresh = True
    assert client.capabilities()["version"] == "1.0"
    sock, t = _odd_server([b'{"id": "{id}", "ok": false, "result": "not_allowed", "reason": "nope"}'])
    try:
        with pytest.raises(ArmApiError, match="not_allowed"):
            _client_of(sock).status()
    finally:
        t.join()
        sock.close()
    sock, t = _odd_server([b'{"id": "{id}", "ok": true}'])
    try:
        with pytest.raises(ArmApiError):
            _client_of(sock).capabilities()
    finally:
        t.join()
        sock.close()


def test_request_ids_unique_and_prefixed(fake, client):
    for _ in range(50):
        client.status()
    ids = [r["id"] for r in fake.requests]
    assert len(ids) == 50 and len(set(ids)) == 50
    assert all(i.startswith("ma") for i in ids)


def test_concurrent_requests(fake, client):
    results: list[bool] = []

    def work() -> None:
        results.append(client.status()["robot"] == "fake_arm")

    threads = [threading.Thread(target=work) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert results == [True] * 8
