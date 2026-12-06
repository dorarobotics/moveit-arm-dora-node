from __future__ import annotations

import copy

import pytest

from moveit_arm_node.declarations import (
    NODE_LOCAL_VERBS,
    SAFETY_VERBS,
    TIERS,
    VERB_CMDS,
    advertised_verbs,
    arm_declaration,
    capabilities_advert,
)
from moveit_arm_node.fake_arm_api import FakeArmApi

P = "vendor.dora_moveit.arm."


def _caps(**kw):
    fake = FakeArmApi(port=0, **kw)
    try:
        return fake.handle({"cmd": "capabilities"})["capabilities"]
    finally:
        fake.stop()


@pytest.fixture
def caps():
    return _caps(gripper=True)


def test_verbs_follow_capabilities(caps):
    with_g = advertised_verbs(caps)
    assert P + "gripper.open" in with_g and P + "gripper.set" in with_g
    assert P + "motion.move_to_named" in with_g and P + "state.get" in with_g
    assert with_g == sorted(with_g) and len(with_g) == len(set(with_g))
    no_g = advertised_verbs(_caps(gripper=False))
    assert not [v for v in no_g if ".gripper." in v]
    assert P + "motion.move_to_named" in no_g


def test_no_verb_maps_to_release():
    assert "release" not in VERB_CMDS.values()


def test_a_command_off_the_app_port_is_not_advertised(caps):
    caps["commands"]["move_relative"]["ports"] = ["operator"]
    verbs = advertised_verbs(caps)
    assert P + "motion.move_relative" not in verbs
    assert P + "motion.move_to_named" in verbs


def test_odd_capabilities_never_raise():
    base = sorted(NODE_LOCAL_VERBS + SAFETY_VERBS)
    assert advertised_verbs({}) == base
    assert advertised_verbs({"commands": {"move_named": {"ports": "app"}}}) == base
    assert advertised_verbs({"commands": {"move_named": None}}) == base
    assert advertised_verbs({"commands": []}) == base


def test_safety_verbs_advertised_before_capabilities():
    assert advertised_verbs(None) == sorted(NODE_LOCAL_VERBS + SAFETY_VERBS)


def test_every_verb_has_a_tier():
    assert set(VERB_CMDS) | set(NODE_LOCAL_VERBS) <= set(TIERS)
    assert TIERS["robot.estop"] == "emergency_override"
    assert TIERS[P + "motion.stop"] == "safe_motion"
    assert TIERS[P + "gripper.close"] == "safe_motion"
    assert TIERS[P + "state.get"] == "observe"
    assert TIERS["robot.release_control"] == "observe"


def test_arm_declaration(caps):
    decl = arm_declaration(caps)
    assert decl["chain"] == caps["chains"][0]["name"]
    assert decl["joints"][0]["name"] == "j1" and decl["joints"][0]["lower"] == -2.8
    assert decl["named_poses"] == ["home", "ready", "safe"]
    assert decl["arm_api"] == "1.0"
    assert decl["description_sha256"] == caps["description_sha256"]
    assert decl["robot"] == caps["robot"] and decl["instance_id"] == caps["instance_id"]
    for key in ("end_effector", "limits", "frames", "units"):
        assert decl[key] == caps[key]


def test_arm_declaration_picks_the_commandable_chain(caps):
    other = {"name": "aux", "commandable": False, "joints": [], "named_poses": ["x"]}
    caps["chains"].insert(0, other)
    assert arm_declaration(caps)["chain"] == caps["chains"][1]["name"]


def test_arm_declaration_returns_copies(caps):
    before = copy.deepcopy(caps)
    decl = arm_declaration(caps)
    decl["joints"][0]["lower"] = 99
    decl["joints"].append({})
    decl["named_poses"].append("new")
    decl["limits"]["x"] = 1
    assert caps == before


def test_advert_shape(caps):
    registered = {"robot.estop", "robot.heartbeat", P + "state.get", P + "gripper.open"}
    adv = capabilities_advert("arm1", 1000, caps, registered)
    assert adv["spec_version"] == "1.0.0" and adv["vendor"] == "dora_moveit"
    assert adv["model"] == caps["robot"] and adv["robot_id"] == "arm1"
    assert adv["heartbeat_timeout_ms"] == 1000
    assert adv["safety"] == {"heartbeat_timeout_ms": 1000}
    assert adv["streams"] == ["state", "capabilities", "safety_event"]
    assert adv["commands"] == [
        {"verb": v, "safety_tier": TIERS[v]} for v in sorted(registered)
    ]
    assert adv["arm"] == arm_declaration(caps)


def test_advert_before_capabilities():
    adv = capabilities_advert("arm1", 500, None, set(NODE_LOCAL_VERBS) | set(SAFETY_VERBS))
    assert adv["model"] == "arm" and adv["arm"] is None
    assert [c["verb"] for c in adv["commands"]] == sorted(NODE_LOCAL_VERBS + SAFETY_VERBS)


def test_advert_model_falls_back_to_arm_when_the_robot_is_not_named(caps):
    for robot in (None, ""):
        adv = capabilities_advert("arm1", 1000, {**caps, "robot": robot}, set(SAFETY_VERBS))
        assert adv["model"] == "arm"
    del caps["robot"]
    assert capabilities_advert("arm1", 1000, caps, set(SAFETY_VERBS))["model"] == "arm"
