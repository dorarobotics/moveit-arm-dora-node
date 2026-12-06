"""The state verbs and the state stream, fed by arm_api's status (FakeArmBridge)."""
from __future__ import annotations

from moveit_arm_node.declarations import arm_declaration
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_capabilities, arm_status

DESCRIBE = "vendor.dora_moveit.arm.state.describe"
GET = "vendor.dora_moveit.arm.state.get"


def _node() -> tuple[MoveItArmNode, FakeArmBridge]:
    b = FakeArmBridge()
    n = MoveItArmNode(robot_id="arm-test", arm_bridge=b)
    n.install_common_verbs()
    n.install_state_verbs()
    return n, b


def test_state_describe_before_and_after_capabilities():
    n, b = _node()
    out = n.dispatch(DESCRIBE, {})
    assert (out["ok"], out["code"]) == (False, "VENDOR_ERROR")
    assert "no capabilities" in out["msg"]
    b.set_view(None, error="arm_api not reachable on 127.0.0.1:19989 (capabilities)",
               capabilities=None)
    out = n.dispatch(DESCRIBE, {})
    assert "no capabilities" in out["msg"] and "not reachable" in out["msg"]
    caps = arm_capabilities()
    b.set_view(arm_status(), caps)
    out = n.dispatch(DESCRIBE, {})
    assert (out["ok"], out["code"]) == (True, "0")
    assert out["data"] == arm_declaration(caps)


def test_snapshot_fields():
    n, b = _node()
    b.set_view(arm_status())
    b.move("move_named", name="home", motion_id="m1")
    b.finish("m1", "SUCCEEDED")
    snap = n.state_snapshot()
    assert snap["robot_id"] == "arm-test"
    assert snap["joint_names"] == ["j1", "j2", "j3", "j4"]
    assert snap["joint_positions"] == [0.3, -0.4, 0.6, 0.0]
    assert snap["tool_pose"] == {"position": [0.3, 0.0, 0.5],
                                 "orientation": [0.0, 0.0, 0.0, 1.0], "frame": "base"}
    assert snap["gripper"] == {"position": 1.0, "state": "reached", "fault": None}
    assert snap["motion"] == {"motion_id": "m1", "cmd": "move_named", "state": "SUCCEEDED",
                              "phase": "done", "reason": ""}
    assert snap["gripper_motion"] is None
    assert (snap["estopped"], snap["estop_reason"]) == (False, None)
    assert snap["controller_holder"] is None
    assert snap["arm_api"] == b.view().summary()
    assert snap["arm_api"]["connected"] is True


def test_snapshot_without_a_gripper():
    n, b = _node()
    b.set_view(arm_status(gripper=False), arm_capabilities(gripper=False))
    assert n.state_snapshot()["gripper"] is None


def test_snapshot_shows_the_controller_holder():
    n, b = _node()
    b.set_view(arm_status())
    n._guard.acquire("octos")
    assert n.state_snapshot()["controller_holder"] == "octos"


def test_snapshot_when_arm_api_does_not_answer():
    n, b = _node()
    b.set_view(arm_status(), error="no reply from arm_api on 127.0.0.1:19989 within 1 s (status)")
    snap = n.state_snapshot()
    for key in ("joint_names", "joint_positions", "tool_pose", "gripper", "motion",
                "gripper_motion"):
        assert snap[key] is None, key
    assert snap["arm_api"]["connected"] is False
    assert snap["arm_api"]["error"].startswith("no reply from arm_api")


def test_snapshot_does_not_report_an_old_status_as_current():
    n, b = _node()
    b.set_view(arm_status(latch_reason="operator"), age_s=3.0)
    snap = n.state_snapshot()
    assert snap["joint_positions"] is None
    assert snap["estopped"] is False  # an old latch is not shown as a current one
    assert "3.0 s old" in snap["arm_api"]["error"]


def test_snapshot_before_any_poll():
    n, _ = _node()
    snap = n.state_snapshot()
    assert snap["joint_positions"] is None
    assert snap["arm_api"] == {"connected": False, "error": "no status from arm_api yet"}


def test_snapshot_reflects_a_latch_at_the_robot():
    n, b = _node()
    b.set_view(arm_status(latch_reason="x"))
    snap = n.state_snapshot()
    assert (snap["estopped"], snap["estop_reason"]) == (True, "arm_api:x")
    assert n.is_estopped is False  # shown, not latched: released at the robot, it clears
    b.set_view(arm_status())
    assert n.state_snapshot()["estopped"] is False


def test_the_node_latch_wins_over_a_latch_at_the_robot():
    n, b = _node()
    b.set_view(arm_status(latch_reason="estop"))
    n.dispatch("robot.estop", {"reason": "manual"})
    snap = n.state_snapshot()
    assert (snap["estopped"], snap["estop_reason"]) == (True, "manual")
    b.set_view(arm_status())  # released at the robot: the node stays latched
    assert n.state_snapshot()["estop_reason"] == "manual"


def test_snapshot_seq_monotonic_from_1():
    n, _ = _node()
    assert [n.state_snapshot()["seq"] for _ in range(3)] == [1, 2, 3]


def test_snapshot_without_a_bridge():
    n = MoveItArmNode(robot_id="arm-test")
    n.install_common_verbs()
    snap = n.state_snapshot()
    assert (snap["seq"], snap["joint_positions"]) == (1, None)
    assert snap["arm_api"]["connected"] is False


def test_state_get_is_the_snapshot_without_using_a_stream_seq():
    n, b = _node()
    b.set_view(arm_status())
    out = n.dispatch(GET, {})
    assert (out["ok"], out["code"]) == (True, "0")
    snap = n.state_snapshot()
    assert snap["seq"] == 1
    assert out["data"] == {k: v for k, v in snap.items() if k != "seq"}


def test_state_get_when_arm_api_does_not_answer():
    n, b = _node()
    b.set_view(None, error="arm_api not reachable on 127.0.0.1:19989 (status)")
    out = n.dispatch(GET, {})
    assert out["ok"] is True  # the node's own state is still known
    assert out["data"]["joint_positions"] is None
    assert "not reachable" in out["data"]["arm_api"]["error"]


def test_poll_arm_polls_the_bridge():
    n, b = _node()
    n.poll_arm()
    n.poll_arm()
    assert b.polls == 2
