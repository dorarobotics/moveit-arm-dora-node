"""The node's bridge and runtime against the real core arm_api server (``ArmCommandState``).

Drift guard: skipped unless dora-moveit is importable. Run it with the core's interpreter, e.g.
``PYTHONPATH=. <core venv>/bin/python -m pytest tests/test_core_contract.py``.
"""
from __future__ import annotations

import socket
import threading
import time
from collections.abc import Iterator
from types import SimpleNamespace
from typing import Any

import pytest

pytest.importorskip("dora_moveit.arm_api.server")

import dora_moveit.config as core_config
from dora_moveit.arm_api.server import (
    ArmCommandConfig,
    ArmCommandState,
    note_input,
    step,
)
from dora_moveit.arm_api.udp import drain, make_socket
from dora_moveit.conformance import REF_ARM_PACKAGE
from dora_moveit.description.arm import load_arm_description

from moveit_arm_node.arm_api import ArmApiClient
from moveit_arm_node.arm_bridge import DoraMoveitArmBridge
from moveit_arm_node.declarations import advertised_verbs
from moveit_arm_node.fake_arm_api import FakeArmApi
from moveit_arm_node.node import MoveItArmNode
from moveit_arm_node.runtime import MoveItArmRuntime
from tests.core_driver import HOME, FakeDriver
from tests.test_runtime import NAMED, RID, FakeDoraNode, _call, _cmd_request

REF_ARM_DESCRIPTION = REF_ARM_PACKAGE / "arms" / "ref_arm.arm.yaml"
READY = [0.0, 0.5, -0.5, 1.0]


def _free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = int(s.getsockname()[1])
    s.close()
    return port


@pytest.fixture
def core(monkeypatch: pytest.MonkeyPatch) -> Iterator[SimpleNamespace]:
    """The core's app port, served by the core's own drain/step on a thread."""
    monkeypatch.delenv("ROBOT_CONFIG_MODULE", raising=False)
    monkeypatch.setenv("ROBOT_DESCRIPTION", str(REF_ARM_DESCRIPTION))
    monkeypatch.setattr(core_config, "_cached_config", None)
    sock = make_socket(0)
    port = sock.getsockname()[1]
    driver = FakeDriver()
    state = ArmCommandState(
        ArmCommandConfig(operator_port=_free_udp_port(), app_port=port),
        driver,
        load_arm_description(REF_ARM_DESCRIPTION),
    )
    stop = threading.Event()

    def run() -> None:
        while not stop.is_set():
            now = time.monotonic()
            # the safety gate's status: latched once the driver was told to estop
            latched = any(c[0] == "estop" for c in list(driver.calls))
            driver.gate = {
                "stamp": 1000.0 + now, "mode": "local", "latched": latched,
                "latch_reason": "estop" if latched else None, "dropped": 0,
                "last_drop": None, "adapter": None,
            }
            note_input(state, "gate_status", now)
            drain(sock, "app", state, now)
            step(state, now)
            time.sleep(0.01)

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    try:
        yield SimpleNamespace(port=port, driver=driver, state=state)
    finally:
        stop.set()
        thread.join()
        sock.close()


def _runtime(port: int) -> MoveItArmRuntime:
    bridge = DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{port}", timeout_s=1.0))
    node = MoveItArmNode(robot_id=RID, arm_bridge=bridge)
    node.install_common_verbs()
    node.install_state_verbs()
    node.install_motion_verbs()
    node.install_gripper_verbs()
    return MoveItArmRuntime(node)


def _wait(cond: Any, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.02)
    return bool(cond())


def test_bridge_accepts_the_real_app_port(core: SimpleNamespace) -> None:
    bridge = DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{core.port}", timeout_s=1.0))
    assert _wait(lambda: (bridge.poll(), bridge.view().connected)[1])
    verbs = advertised_verbs(bridge.view().capabilities)
    assert any(".motion." in v for v in verbs)
    assert not any(".gripper." in v for v in verbs)  # ref_arm has no gripper


def test_move_to_named_reply_from_the_real_core(core: SimpleNamespace) -> None:
    core.driver.plan_answer = (True, [HOME, READY], "")
    core.driver.exec_answer = True
    rt = _runtime(core.port)
    out = FakeDoraNode()
    rt.on_event(_cmd_request(NAMED, {"name": "ready"}, request_id="c1", target=RID), out)
    assert _wait(lambda: (rt.poll_arm_once(out), bool(out.by_id("cmd_response")))[1], 8.0)
    (resp,) = out.by_id("cmd_response")
    assert (resp["ok"], resp["request_id"]) == (True, "c1")
    assert resp["data"]["motion"]["state"] == "SUCCEEDED"


def test_estop_latches_the_real_core(core: SimpleNamespace) -> None:
    rt = _runtime(core.port)
    assert _call(rt, "robot.estop", {"reason": "contract"})["ok"] is True
    assert any(c[0] == "estop" for c in core.driver.calls)
    bridge = DoraMoveitArmBridge(ArmApiClient(f"127.0.0.1:{core.port}", timeout_s=1.0))

    def latched() -> bool:
        bridge.poll()
        return (bridge.view().part("gate") or {}).get("latched") is True

    assert _wait(latched)


def test_fake_matches_core_shapes(core: SimpleNamespace) -> None:
    real = ArmApiClient(f"127.0.0.1:{core.port}", timeout_s=1.0)
    fake = FakeArmApi(gripper=False)
    try:
        assert set(fake.handle({"cmd": "capabilities"})["capabilities"]) == set(real.capabilities())
        assert _wait(lambda: real.status().get("gate", {}).get("latched") is not None)
        assert set(fake.handle({"cmd": "status"})["status"]) == set(real.status())
    finally:
        fake.stop()
