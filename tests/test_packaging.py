"""Packaging: one version everywhere, the plugin manifest, the dependencies and the examples."""
from __future__ import annotations

import ast
import importlib
import importlib.util
import re
import socket
import sys
from pathlib import Path
from typing import Any

import pytest
import yaml

import moveit_arm_node
from moveit_arm_node import declarations
from moveit_arm_node.arm_api import DEFAULT_ADDR, ArmApiClient
from moveit_arm_node.node import MoveItArmNode
from tests.fakes import FakeArmBridge, arm_capabilities, arm_status

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = ROOT / "moveit_arm_node"
EXAMPLES = ROOT / "examples"
VERSION = "0.2.0"
OUTPUTS = ["cmd_response", "capabilities", "state", "safety_event"]
# arm_api's default ports on a robot: 9988 (operator) and 9989 (application). The examples
# use 19988 / 19989 instead.
DEFAULT_PORT = re.compile(r"(?<!\d)99(88|89)(?!\d)")
FORBIDDEN_IMPORTS = ("httpx", "mujoco", "numpy")
_P = "vendor.dora_moveit.arm."


def _pyproject() -> dict[str, Any]:
    return tomllib.loads((ROOT / "pyproject.toml").read_text())


def _plugin() -> dict[str, Any]:
    plugin: dict[str, Any] = yaml.safe_load((ROOT / "plugin.yaml").read_text())
    return plugin


def test_versions_agree():
    assert _pyproject()["project"]["version"] == VERSION
    assert _plugin()["version"] == VERSION
    assert moveit_arm_node.__version__ == VERSION


def test_plugin_yaml():
    plugin = _plugin()
    assert plugin["id"] == "moveit-arm"
    assert plugin["spec_version"] == "1.0.0"
    assert plugin["vendor"] == "dora_moveit" == declarations.VENDOR
    assert plugin["model"] == "arm"
    assert plugin["inputs"] == ["cmd_request"]
    assert plugin["outputs"] == OUTPUTS
    assert plugin["config"] == {"heartbeat_timeout_ms": 1000, "dora_moveit_arm_api": "127.0.0.1:9989"}
    assert plugin["config"]["dora_moveit_arm_api"] == DEFAULT_ADDR  # the node's own default
    module, _, name = plugin["class_path"].partition(":")
    assert getattr(importlib.import_module(module), name) is MoveItArmNode


def _imported(tree: ast.AST) -> set[str]:
    """Every module an import statement, ``__import__`` or ``import_module`` names (any depth)."""
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            names.add(node.module)
        elif (isinstance(node, ast.Call) and node.args
              and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str)
              and ((isinstance(node.func, ast.Name) and node.func.id == "__import__")
                   or (isinstance(node.func, ast.Attribute) and node.func.attr == "import_module"))):
            names.add(node.args[0].value)
    return names


def test_no_core_or_old_backend_imports():
    """Nothing imports dora-moveit (any version), httpx, mujoco or numpy, even lazily."""
    files = sorted(PACKAGE.rglob("*.py"))
    assert files
    bad = []
    for path in files:
        for name in sorted(_imported(ast.parse(path.read_text(), str(path)))):
            top = name.split(".")[0]
            if top.startswith("dora_moveit") or top in FORBIDDEN_IMPORTS:
                bad.append(f"{path.relative_to(ROOT)}: {name}")
    assert bad == []


def test_dependencies():
    pyproject = _pyproject()
    project = pyproject["project"]
    assert project["description"] == (
        "SPEC-VENDOR-NODE-V1 dora node: a thin client of dora-moveit's arm command interface "
        "arm_api 1.0"
    )
    assert project["dependencies"] == ["dora-rs>=0.2.1", "pyarrow>=14"]
    assert "runtime" not in project.get("optional-dependencies", {})
    overrides = pyproject["tool"]["mypy"]["overrides"]
    assert [m for o in overrides for m in o["module"]] == ["dora", "pyarrow"]


# ---- examples ----


def test_examples_never_use_default_ports():
    files = sorted([*EXAMPLES.glob("*.yml"), *EXAMPLES.glob("*.py")])
    assert files
    hits = [f"{path.name}:{n}: {line.strip()}"
            for path in files
            for n, line in enumerate(path.read_text().splitlines(), 1)
            if DEFAULT_PORT.search(line)]
    assert hits == []


def test_example_dataflow():
    flow = yaml.safe_load((EXAMPLES / "dataflow-standalone.yml").read_text())
    nodes = {node["id"]: node for node in flow["nodes"]}
    assert list(nodes) == ["fake_arm_api", "moveit_arm", "cmd_driver", "printer"]

    fake = nodes["fake_arm_api"]
    assert fake["args"] == "python fake_arm_api.py"
    assert fake["env"] == {"FAKE_ARM_API_PORT": "19989", "FAKE_ARM_API_OPERATOR_PORT": "19988"}

    arm = nodes["moveit_arm"]
    assert arm["args"] == "python -m moveit_arm_node"
    assert arm["env"]["DORA_MOVEIT_ARM_API"] == "127.0.0.1:19989"
    assert arm["env"]["ARM_API_OPERATOR_PORT"] == "19988"
    assert arm["env"]["HEARTBEAT_TIMEOUT_MS"] == "3000"
    assert arm["inputs"] == {"cmd_request": "cmd_driver/cmd_request"}
    assert arm["outputs"] == OUTPUTS == _plugin()["outputs"]

    driver = nodes["cmd_driver"]
    assert driver["env"]["TARGET"] == arm["env"]["ROBOT_ID"]
    assert driver["outputs"] == ["cmd_request"]
    assert nodes["printer"]["inputs"] == {out: f"moveit_arm/{out}" for out in OUTPUTS}

    for node in nodes.values():  # every script a node runs is in examples/
        script = node["args"].split()[-1]
        if script.endswith(".py"):
            assert (EXAMPLES / script).is_file(), script


def _launcher(monkeypatch: pytest.MonkeyPatch) -> Any:
    """examples/fake_arm_api.py, loaded with dora unavailable (any dora import raises)."""
    monkeypatch.setitem(sys.modules, "dora", None)
    spec = importlib.util.spec_from_file_location("example_fake_arm_api",
                                                  EXAMPLES / "fake_arm_api.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_example_launcher_stops_on_a_taken_port(monkeypatch):
    """A taken port ends the launcher before it imports dora or joins the dataflow."""
    launcher = _launcher(monkeypatch)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as taken:
        taken.bind(("127.0.0.1", 0))
        port = taken.getsockname()[1]
        monkeypatch.setenv("FAKE_ARM_API_PORT", str(port))
        monkeypatch.setenv("FAKE_ARM_API_OPERATOR_PORT", "19988")
        with pytest.raises(SystemExit) as exit_info:
            launcher.main()  # ImportError instead would mean dora came first
    assert f"cannot bind 127.0.0.1:{port}" in str(exit_info.value.code)


def test_example_launcher_serves_a_free_port(monkeypatch):
    launcher = _launcher(monkeypatch)
    monkeypatch.setenv("FAKE_ARM_API_PORT", "0")
    monkeypatch.setenv("FAKE_ARM_API_OPERATOR_PORT", "19988")
    fake = launcher.start_fake()
    try:
        caps = ArmApiClient(fake.addr).capabilities()
        assert caps["ports"] == {"operator": 19988, "app": fake.port}
    finally:
        fake.stop()


def _script() -> list[tuple[str, dict[str, Any]] | None]:
    """``SCRIPT`` of examples/cmd_driver.py, read without importing dora."""
    tree = ast.parse((EXAMPLES / "cmd_driver.py").read_text())
    for node in tree.body:
        target = node.target if isinstance(node, ast.AnnAssign) else (
            node.targets[0] if isinstance(node, ast.Assign) else None)
        if isinstance(target, ast.Name) and target.id == "SCRIPT":
            assert node.value is not None
            script: list[tuple[str, dict[str, Any]] | None] = ast.literal_eval(node.value)
            return script
    raise AssertionError("examples/cmd_driver.py has no SCRIPT")


def test_example_script():
    steps = [step for step in _script() if step is not None]
    assert [verb for verb, _ in steps] == [
        "robot.get_capabilities",
        _P + "state.describe",
        _P + "motion.move_to_named",
        _P + "state.get",
        _P + "motion.move_relative",
        _P + "gripper.close",
        _P + "motion.stop",
        "robot.estop",
        _P + "motion.move_to_named",
    ]
    assert {verb for verb, _ in steps} <= set(declarations.advertised_verbs(arm_capabilities()))


def test_example_script_runs_on_the_node():
    """Each step is taken; the last motion is refused because the node is estopped."""
    bridge = FakeArmBridge()
    bridge.set_view(arm_status())
    node = MoveItArmNode(robot_id="arm-demo", arm_bridge=bridge)
    node.install_common_verbs()
    node.install_state_verbs()
    node.install_motion_verbs()
    node.install_gripper_verbs()
    codes = []
    for step in _script():
        if step is None:
            continue
        reply = node.dispatch(*step)
        if reply["code"] == "DEFERRED":  # the motion ends at once
            motion_id = reply["data"]["motion_id"]
            bridge.finish(motion_id, "SUCCEEDED")
            reply = node.motion_outcome(motion_id)
            assert reply is not None
        codes.append(reply["code"])
    assert codes == ["0"] * 8 + ["VENDOR_ERROR"]
    assert node.estop_reason == "demo"
