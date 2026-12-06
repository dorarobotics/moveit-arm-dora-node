"""The smoke test's guards, checked in every run (the smoke test itself is opt-in).

It never runs against arm_api's default ports, where a real arm may answer: the skip is decided
from the settings alone, and nothing is sent to check it. It moves nothing on an arm other than
dora-moveit's reference arm: checked against the toy server on a free port.
"""
from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

import tests.test_sim_smoke as smoke
from moveit_arm_node.fake_arm_api import FakeArmApi
from tests.test_sim_smoke import default_port_refusal


@pytest.mark.parametrize("api,operator", [
    ("127.0.0.1:9989", ""),
    ("127.0.0.1:9988", ""),
    ("localhost:9989", "19988"),
    (" 127.0.0.1:9989 ", ""),
    ("127.0.0.1:19989", "9988"),
    ("127.0.0.1:19989", "9989"),
    ("127.0.0.1:19989", " 9988 "),
])
def test_default_ports_are_refused(api, operator):
    reason = default_port_refusal(api, operator)
    assert reason is not None and ("9988" in reason or "9989" in reason)


@pytest.mark.parametrize("api,operator", [
    ("127.0.0.1:19989", "19988"),
    ("127.0.0.1:19989", ""),
    ("", ""),
])
def test_other_ports_are_not_refused(api, operator):
    assert default_port_refusal(api, operator) is None


@pytest.mark.parametrize("api,operator,port", [
    ("127.0.0.1:9989", "19988", "9989"),
    ("127.0.0.1:19989", "9988", "9988"),
])
def test_the_smoke_module_skips_itself_on_a_default_port(monkeypatch, api, operator, port):
    monkeypatch.setenv("MOVEIT_ARM_SMOKE_API", api)
    monkeypatch.setenv("MOVEIT_ARM_SMOKE_OPERATOR", operator)
    # A fresh copy of the module, under another name: only its module level runs, which sends nothing.
    spec = importlib.util.spec_from_file_location(
        "smoke_probe", Path(__file__).with_name("test_sim_smoke.py"))
    assert spec is not None and spec.loader is not None
    probe = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(probe)
    skips = [m for m in probe.pytestmark if m.name == "skipif" and m.args[0]]
    assert any(port in m.kwargs["reason"] for m in skips)


def test_the_rig_moves_nothing_on_an_arm_other_than_ref_arm(monkeypatch):
    with FakeArmApi(auto_step=False) as other:  # its robot is "fake_arm"
        monkeypatch.setattr(smoke, "API", other.addr)
        with pytest.raises(pytest.fail.Exception, match="ref_arm"):
            smoke.Rig().connect(timeout_s=3.0)
        assert {r["cmd"] for r in other.requests} <= {"capabilities", "status"}
    with FakeArmApi(robot="ref_arm", auto_step=False) as ref:
        monkeypatch.setattr(smoke, "API", ref.addr)
        smoke.Rig().connect(timeout_s=3.0)
