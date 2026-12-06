"""Mode C: the typed Python surface, usable without dora."""
from __future__ import annotations

import dataclasses
import runpy
import subprocess
import sys
from pathlib import Path

from moveit_arm_node.arm_api import DEFAULT_ADDR
from moveit_arm_node.client import ArmConfig, MoveItArmClient
from moveit_arm_node.client.state import RobotState
from moveit_arm_node.client.types import Pose
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_status

ROOT = Path(__file__).resolve().parent.parent


def _snapshot(status: dict | None) -> dict:
    bridge = FakeArmBridge()
    bridge.set_view(status)
    node = MoveItArmNode(robot_id="arm-test", arm_bridge=bridge)
    return node.state_snapshot()


def test_robot_state_from_snapshot():
    status = arm_status()
    snap = _snapshot(status)
    s = RobotState.from_snapshot(snap)
    assert {f.name for f in dataclasses.fields(RobotState)} == set(snap)  # the whole stream
    assert s.robot_id == "arm-test"
    assert s.seq == 1
    assert s.joint_names == tuple(status["joints"]["names"])
    assert s.joint_positions == tuple(status["joints"]["positions"])
    assert s.tool_pose == {k: status["tool_pose"][k] for k in ("position", "orientation", "frame")}
    assert s.gripper == {"position": 1.0, "state": "reached", "fault": None}
    assert s.motion is None and s.gripper_motion is None
    assert s.estopped is False and s.estop_reason is None
    assert s.controller_holder is None
    assert s.arm_api is not None and s.arm_api["connected"] is True


def test_robot_state_when_arm_api_is_not_connected():
    s = RobotState.from_snapshot(_snapshot(None))
    assert s.joint_names is None and s.joint_positions is None
    assert s.tool_pose is None and s.gripper is None
    assert s.arm_api == {"connected": False, "error": "no status from arm_api yet"}


def test_robot_state_shows_a_latch_at_the_robot():
    s = RobotState.from_snapshot(_snapshot(arm_status(latch_reason="operator")))
    assert s.estopped is True
    assert s.estop_reason == "arm_api:operator"


def test_robot_state_from_a_minimal_snapshot():
    s = RobotState.from_snapshot({"robot_id": "r", "estopped": True, "estop_reason": "x"})
    assert (s.robot_id, s.estopped, s.estop_reason) == ("r", True, "x")
    assert s.joint_positions is None and s.arm_api is None and s.seq is None


def test_client_constructs_from_config():
    client = MoveItArmClient(config=ArmConfig(robot_id="arm-001"))
    assert client.config.robot_id == "arm-001"
    assert client.config.arm_api == DEFAULT_ADDR
    assert ArmConfig(robot_id="a", arm_api="127.0.0.1:19989").arm_api == "127.0.0.1:19989"


def test_client_docstring_points_at_arm_api_client():
    assert "moveit_arm_node.arm_api.ArmApiClient" in (MoveItArmClient.__doc__ or "")


def test_pose_to_dict():
    pose = Pose(position=(0.4, 0.0, 0.3), orientation=(0.0, 0.0, 0.0, 1.0))
    assert pose.to_dict() == {"position": [0.4, 0.0, 0.3], "orientation": [0.0, 0.0, 0.0, 1.0]}


def test_client_module_loads_without_dora():
    """The client package and arm_api's client import with dora and pyarrow unavailable."""
    code = (
        "import sys\n"
        "sys.modules['dora'] = None\n"
        "sys.modules['pyarrow'] = None\n"
        "import moveit_arm_node.client, moveit_arm_node.client.state, moveit_arm_node.client.types\n"
        "import moveit_arm_node.arm_api\n"
    )
    done = subprocess.run([sys.executable, "-c", code], check=False, cwd=ROOT,
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr


def test_client_only_example_runs(capsys):
    """examples/client_only.py drives the toy server on a free loopback port."""
    runpy.run_path(str(ROOT / "examples" / "client_only.py"), run_name="__main__")
    out = capsys.readouterr().out
    assert "motion SUCCEEDED" in out
    assert "estopped=False" in out
