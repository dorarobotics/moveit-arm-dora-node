"""MoveItArmNode boots with a minimal config or an arm bridge."""
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge


def test_node_constructs_with_minimal_config():
    node = MoveItArmNode(robot_id="arm-test")
    assert node.robot_id == "arm-test"
    assert node.heartbeat_timeout_ms == 1000
    assert (node.is_estopped, node.estop_reason) == (False, None)


def test_node_constructs_with_an_arm_bridge():
    node = MoveItArmNode(robot_id="arm-test", heartbeat_timeout_ms=0, arm_bridge=FakeArmBridge())
    assert node.heartbeat_timeout_ms == 0


def test_node_module_callable():
    """`python -m moveit_arm_node` must be importable (smoke test for __main__)."""
    import moveit_arm_node.__main__  # noqa: F401
