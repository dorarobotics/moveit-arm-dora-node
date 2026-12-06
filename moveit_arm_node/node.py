"""MoveItArmNode — SPEC-V1 verbs on top of dora-moveit's arm_api 1.0 (application port).

Verb -> arm_api, through an ``ArmBridge`` (see ``arm_bridge``):

- ``vendor.dora_moveit.arm.motion.move_to_named`` / ``move_to_joint_state`` / ``move_to_pose`` /
  ``move_relative`` -> ``move_named`` / ``move_joints`` / ``move_pose`` / ``move_relative``
- ``vendor.dora_moveit.arm.gripper.set`` / ``open`` / ``close`` -> ``gripper`` / ``gripper_open`` /
  ``gripper_close``
- ``vendor.dora_moveit.arm.motion.stop`` -> ``stop`` (never refused by the node)
- ``robot.estop`` -> ``estop`` (the node latches too; a person at the robot releases the arm)
- ``robot.heartbeat`` / ``robot.release_control`` / ``robot.get_capabilities`` -> node-local
- ``vendor.dora_moveit.arm.state.describe`` -> ``capabilities``, as the ``arm`` declaration
- ``vendor.dora_moveit.arm.state.get`` -> the polled ``status``, as the state snapshot

A motion or gripper verb answers when its motion ends: once arm_api has acknowledged the motion the
handler returns ``{"code": "DEFERRED", "data": {"motion_id": ...}}``, and the runtime asks
``motion_outcome`` for the reply. The node keeps one unfinished motion per resource (arm, gripper);
it forgets one only when its reply is made, so a motion that ends before the runtime starts waiting
for it is still answered.

While a motion of the node is unfinished, the deadman watches ``robot.heartbeat``. When the
heartbeats lapse, the node latches (``heartbeat_timeout``) and sends arm_api ``stop``, not ``estop``.
The node never sends ``release``. Its own latch lasts until the node restarts; a latch at the robot
is shown in the state and reported once as a safety event.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, cast

from moveit_arm_node import declarations
from moveit_arm_node._watchdog import HeartbeatWatchdog
from moveit_arm_node.arm_bridge import GRIPPER_CMDS, UNREACHABLE, ArmView
from moveit_arm_node.controller_guard import ControllerBusy, ControllerGuard

if TYPE_CHECKING:
    from moveit_arm_node.arm_bridge import ArmBridge, ArmReply

logger = logging.getLogger(__name__)

_P = f"vendor.{declarations.VENDOR}.arm."
STATE_DESCRIBE = _P + "state.describe"
STATE_GET = _P + "state.get"
MOTION_NAMED = _P + "motion.move_to_named"
MOTION_JOINTS = _P + "motion.move_to_joint_state"
MOTION_POSE = _P + "motion.move_to_pose"
MOTION_RELATIVE = _P + "motion.move_relative"
MOTION_STOP = _P + "motion.stop"
GRIPPER_SET = _P + "gripper.set"
GRIPPER_OPEN = _P + "gripper.open"
GRIPPER_CLOSE = _P + "gripper.close"
ESTOP_REASON_MAX = 64  # arm_api's reference client cuts an estop reason to this length
FINAL_STATES = ("SUCCEEDED", "ABORTED", "CANCELED")
DEFAULT_REPLY_DEADLINE_S = 35.0
REPLY_MARGIN_S = 5.0  # added to arm_api's own motion timeout
_MOTION_FIELDS = ("motion_id", "cmd", "state", "phase", "reason")
_POSE_FIELDS = ("position", "orientation", "frame")
_NO_BRIDGE = ArmView(status=None, age_s=None, error="no arm_api bridge", capabilities=None)
# arm_api refusals that mean the caller's params cannot be carried out on this arm
_INVALID_REASONS = frozenset(
    {"bad_params", "unknown_name", "limits", "step_too_long", "multi_chain", "no_end_effector"}
)
_DIRECTIONS: dict[str, tuple[float, float, float]] = {
    "left": (0.0, 1.0, 0.0), "right": (0.0, -1.0, 0.0),
    "up": (0.0, 0.0, 1.0), "down": (0.0, 0.0, -1.0),
    "forward": (1.0, 0.0, 0.0), "back": (-1.0, 0.0, 0.0),
}


def _pick(part: dict[str, Any] | None, keys: tuple[str, ...]) -> dict[str, Any] | None:
    return None if part is None else {k: part.get(k) for k in keys}


def _arm_api_data(reply: ArmReply) -> dict[str, Any]:
    return {"arm_api_result": reply.result, "arm_api_reason": reply.reason}


def _arm_latch(gate: dict[str, Any]) -> str:
    """How the state and the safety events name a latch of arm_api's gate."""
    return f"arm_api:{gate.get('latch_reason') or 'estop'}"


def _instance_id(view: ArmView) -> str | None:
    """The arm_api run the view comes from (its latest status, else its capabilities)."""
    for part in (view.status, view.capabilities):
        if part and part.get("instance_id"):
            return str(part["instance_id"])
    return None


# ---- params: strict, so that nothing is sent for a value the caller did not mean ----


def _number(value: Any, what: str) -> float:
    """A finite JSON number; a bool or a numeric string is not one."""
    number = math.nan
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        try:
            number = float(value)
        except OverflowError:  # an int too large for a float
            pass
    if not math.isfinite(number):
        raise ValueError(f"{what} must be a finite number")
    return number


def _numbers(value: Any, n: int, what: str) -> list[float]:
    if not isinstance(value, list) or len(value) != n:
        raise ValueError(f"{what} must be a list of {n} numbers")
    return [_number(v, f"{what}[{i}]") for i, v in enumerate(value)]


def _fraction(value: Any, what: str) -> float:
    number = _number(value, what)
    if not 0.0 <= number <= 1.0:
        raise ValueError(f"{what} must be 0..1")
    return number


def _source(control_source: Any) -> str:
    if control_source is None or isinstance(control_source, str):
        return control_source or ""
    raise ValueError("control_source must be a string")


def _plan_only(dry_run: Any) -> dict[str, Any]:
    if dry_run is None or dry_run is False:
        return {}
    if dry_run is True:
        return {"plan_only": True}
    raise ValueError("dry_run must be true or false")


def _name(name: Any) -> str:
    if not isinstance(name, str) or not name:
        raise ValueError("name must be a named pose (state.describe lists them)")
    return name


def _joints(joints: Any) -> dict[str, Any]:
    if isinstance(joints, list) and joints:
        return {"positions": [_number(v, f"joints[{i}]") for i, v in enumerate(joints)]}
    if isinstance(joints, dict) and joints and all(isinstance(k, str) for k in joints):
        return {"joints": {k: _number(v, f"joints.{k}") for k, v in joints.items()}}
    raise ValueError("joints must be a list of numbers (rad) or an object {joint name: rad}")


def _pose(pose: Any, position: Any, orientation: Any) -> dict[str, Any]:
    if pose is not None:
        if position is not None or orientation is not None:
            raise ValueError("give pose or position/orientation, not both")
        if not isinstance(pose, dict) or not set(pose) <= {"position", "orientation"}:
            raise ValueError("pose must be {position: [x, y, z], orientation?: [x, y, z, w]}")
        position, orientation = pose.get("position"), pose.get("orientation")
    if position is None:
        raise ValueError("position [x, y, z] (m, base frame) is required")
    fields = {"position": _numbers(position, 3, "position")}
    if orientation is not None:
        fields["orientation"] = _numbers(orientation, 4, "orientation")
    return fields


def _effort(effort: Any) -> dict[str, Any]:
    return {} if effort is None else {"effort": _fraction(effort, "effort")}


def _gripper_position(position: Any, width: Any) -> dict[str, Any]:
    if width is not None:
        raise ValueError("gripper.set takes position 0..1 (1 open, 0 closed), not width")
    if position is None:
        raise ValueError("position 0..1 is required (1 open, 0 closed)")
    return {"position": _fraction(position, "position")}


def relative_delta(
    dx: Any, dy: Any, dz: Any, direction: Any, distance: Any
) -> tuple[float, float, float]:
    """The tool move ``(dx, dy, dz)`` in metres (base frame): the components as given (each
    default 0), or ``distance`` along ``direction`` (left +y, right -y, up +z, down -z,
    forward +x, back -x). Raises ValueError for anything else."""
    if direction is None:
        if distance is not None:
            raise ValueError(f"distance needs a direction ({', '.join(_DIRECTIONS)})")
        x, y, z = (0.0 if v is None else _number(v, k)
                   for k, v in (("dx", dx), ("dy", dy), ("dz", dz)))
        return x, y, z
    if dx is not None or dy is not None or dz is not None:
        raise ValueError("give direction and distance, or dx/dy/dz, not both")
    unit = _DIRECTIONS.get(direction.lower()) if isinstance(direction, str) else None
    if unit is None:
        raise ValueError(f"direction must be one of {', '.join(_DIRECTIONS)}")
    if distance is None:
        raise ValueError("direction needs a distance (m)")
    d = _number(distance, "distance")
    if d < 0:
        raise ValueError("distance must be >= 0 (m)")
    x, y, z = (u * d + 0.0 for u in unit)  # + 0.0: no -0.0
    return x, y, z


# ---- replies ----


def refusal(what: str, reply: ArmReply) -> dict[str, Any]:
    """The SPEC reply to a command that arm_api did not take (or that never reached it)."""
    if reply.result == "busy":
        code = "CONTROLLER_BUSY"
    elif reply.result == "bad_request" or (
        reply.result == "refused" and reply.reason in _INVALID_REASONS
    ):
        code = "INVALID_PARAMS"
    else:
        code = "VENDOR_ERROR"
    detail = f"{reply.result} ({reply.reason})" if reply.reason else reply.result
    return {"ok": False, "code": code, "msg": f"arm_api did not take {what}: {detail}",
            "data": _arm_api_data(reply)}


def outcome(record: dict[str, Any], *, deadman: bool) -> dict[str, Any]:
    """The SPEC reply for a final motion record. ``deadman``: the node's deadman sent the stop."""
    state, reason = record.get("state"), str(record.get("reason") or "")
    if state == "SUCCEEDED":
        return {"ok": True, "code": "0", "data": {"motion": record}}
    if state == "CANCELED" and deadman and reason == "user":
        reason = "heartbeat_timeout"
    word = {"ABORTED": "aborted", "CANCELED": "canceled"}.get(str(state), f"ended {state}")
    msg = f"motion {word}: {reason}" if reason else f"motion {word}"
    return {"ok": False, "code": "VENDOR_ERROR", "msg": msg, "data": {"motion": record}}


@dataclass
class _Motion:
    """A motion or gripper motion of this node whose reply has not been made yet."""

    motion_id: str
    holder: str  # the control_source that started it
    instance_id: str | None = None  # arm_api's run when it acknowledged the motion
    record: dict[str, Any] | None = None  # a record that came with the acknowledgement
    deadman: bool = False  # the node's deadman stopped it


class MoveItArmNode:
    """Spec-conforming dora node. Verbs are dispatched by name in `dispatch`."""

    def __init__(
        self,
        *,
        robot_id: str,
        heartbeat_timeout_ms: int = 1000,
        arm_bridge: ArmBridge | None = None,
    ) -> None:
        self.robot_id = robot_id
        self.heartbeat_timeout_ms = heartbeat_timeout_ms
        self._verbs: dict[str, Callable[..., Any]] = {}
        self.is_estopped: bool = False
        self.estop_reason: str | None = None
        self._guard = ControllerGuard()
        self._bridge = arm_bridge
        self._watchdog = HeartbeatWatchdog(
            timeout_s=heartbeat_timeout_ms / 1000.0,
            on_timeout=self._on_heartbeat_timeout,
        )
        self._safety_events: list[dict[str, Any]] = []
        self._arm_latch_seen = False  # arm_api's gate was seen latched since last seen unlatched
        # resource ("arm", "gripper") -> its unfinished motion; the guard, the watchdog and the
        # node's latch are changed under this lock too
        self._motions: dict[str, _Motion] = {}
        self._motions_lock = threading.RLock()
        # Every state and safety envelope carries a `seq` that starts at 1 (a since=0 poll
        # of the bridge must see the first one); stamped under a lock because the runtime's
        # workers and the verb thread all produce them.
        self._state_seq = 0
        self._safety_seq = 0
        self._seq_lock = threading.Lock()

    def register_verb(self, name: str, handler: Callable[..., Any]) -> None:
        if name in self._verbs:
            raise ValueError(f"verb already registered: {name}")
        self._verbs[name] = handler

    def dispatch(self, verb: str, args: dict[str, Any]) -> dict[str, Any]:
        if verb not in self._verbs:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": f"unknown verb: {verb}"}
        try:
            return cast("dict[str, Any]", self._verbs[verb](**args))
        except TypeError as e:
            # Missing/extra/wrong-typed args reach the handler via **args; surface
            # them as a clean INVALID_PARAMS envelope instead of crashing the loop.
            return {"ok": False, "code": "INVALID_PARAMS", "msg": f"bad arguments for {verb}: {e}"}

    def install_common_verbs(self) -> None:
        """Register the four SPEC-V1 §8.1 common verbs."""
        self.register_verb("robot.heartbeat", self._verb_heartbeat)
        self.register_verb("robot.estop", self._verb_estop)
        self.register_verb("robot.release_control", self._verb_release_control)
        self.register_verb("robot.get_capabilities", self._verb_get_capabilities)

    def install_state_verbs(self) -> None:
        """Register vendor.dora_moveit.arm.state verbs."""
        if self._bridge is None:
            raise ValueError("arm_bridge required to install state verbs")
        self.register_verb(STATE_DESCRIBE, self._verb_state_describe)
        self.register_verb(STATE_GET, self._verb_state_get)

    def install_motion_verbs(self) -> None:
        """Register vendor.dora_moveit.arm.motion verbs."""
        if self._bridge is None:
            raise ValueError("arm_bridge required to install motion verbs")
        self.register_verb(MOTION_NAMED, self._verb_move_to_named)
        self.register_verb(MOTION_JOINTS, self._verb_move_to_joint_state)
        self.register_verb(MOTION_POSE, self._verb_move_to_pose)
        self.register_verb(MOTION_RELATIVE, self._verb_move_relative)
        self.register_verb(MOTION_STOP, self._verb_motion_stop)

    def install_gripper_verbs(self) -> None:
        """Register vendor.dora_moveit.arm.gripper verbs (advertised only on an arm with one)."""
        if self._bridge is None:
            raise ValueError("arm_bridge required to install gripper verbs")
        self.register_verb(GRIPPER_SET, self._verb_gripper_set)
        self.register_verb(GRIPPER_OPEN, self._verb_gripper_open)
        self.register_verb(GRIPPER_CLOSE, self._verb_gripper_close)

    def _view(self) -> ArmView:
        return self._bridge.view() if self._bridge is not None else _NO_BRIDGE

    def _queue_safety_event(self, payload: dict[str, Any]) -> None:
        with self._seq_lock:
            self._safety_seq += 1
            self._safety_events.append({**payload, "seq": self._safety_seq})

    # ---- common verbs ----

    def _verb_heartbeat(self) -> dict[str, Any]:
        self._watchdog.heartbeat()
        return {"ok": True, "code": "0"}

    def tick_watchdog(self) -> None:
        """One deadman check (the runtime calls this at 10 Hz)."""
        self._watchdog.tick()

    def _latch(self, reason: str) -> None:
        """Latch the node until it restarts: no motion verb is sent from now on."""
        with self._motions_lock:
            self.estop_reason = reason  # first: whoever sees the latch sees its reason
            self.is_estopped = True
            self._watchdog.disarm()

    def _on_heartbeat_timeout(self, _t: float) -> None:
        # Heartbeats lapsed while a motion was unfinished (watchdog worker thread). Not an
        # e-stop: latch the node and bring the arm and the gripper to rest with a stop.
        with self._motions_lock:
            if self.is_estopped:  # latched already (an estop, or a tick that raced its disarm):
                return  # its reason stands, and the arm has had its stop or estop
            logger.warning("heartbeat timeout on %s: latching the node and sending stop",
                           self.robot_id)
            self._latch("heartbeat_timeout")
            for motion in self._motions.values():  # marked before the stop can end them
                motion.deadman = True
        result = None
        if self._bridge is not None:  # outside the lock: a round trip, and its one resend
            stop = self._bridge.stop()
            result = stop.result
            if not stop.ok:
                logger.error("heartbeat timeout: arm_api did not take the stop: %s %s",
                             stop.result, stop.reason)
        self._queue_safety_event(
            {"kind": "heartbeat_timeout", "robot_id": self.robot_id, "stop": result})

    def _verb_estop(self, /, *, reason: object = None, **unknown: object) -> dict[str, Any]:
        # Never refused for its params: unknown ones are ignored (`self` is positional-only,
        # so even a param named "self" lands here), a reason that is not text is turned into
        # text, and a missing or empty one reads "unspecified".
        if unknown:
            logger.warning("estop: ignoring unknown params %s", sorted(unknown))
        text = ("" if reason is None else str(reason)) or "unspecified"
        self._latch(text)
        self._queue_safety_event({"kind": "estop", "robot_id": self.robot_id, "reason": text})
        if self._bridge is None:
            return {"ok": True, "code": "0"}
        # A latched flag in the node does not stop the arm: e-stop arm_api too.
        reply = self._bridge.estop(text[:ESTOP_REASON_MAX])
        if not reply.ok:
            logger.error("estop: arm_api did not confirm its e-stop: %s %s",
                         reply.result, reply.reason)
            return {
                "ok": False,
                "code": "VENDOR_ERROR",
                "msg": "estop latched in the node, but the arm did not confirm its e-stop: "
                f"{reply.result} {reply.reason}".rstrip(),
                "data": _arm_api_data(reply),
            }
        return {"ok": True, "code": "0"}

    def _verb_release_control(self, *, control_source: str = "") -> dict[str, Any]:
        # Only the holder releases; anyone else's call changes nothing, and the holder stays
        # watched. No motion of the holder may run on unwatched: a stop naming it is sent first,
        # and the deadman stays armed unless arm_api took that stop (ok) or the motion had
        # ended (not_active).
        with self._motions_lock:
            if self._guard.holder != control_source:
                return {"ok": True, "code": "0"}
            mine = [m.motion_id for r in ("arm", "gripper")
                    if (m := self._motions.get(r)) is not None and m.holder == control_source]
        stopped = True  # nothing to stop
        for motion_id in mine:  # outside the lock: a round trip, and its one resend
            assert self._bridge is not None
            # It acts only while that motion is active (and then holds the arm and the
            # gripper); one that has ended answers not_active and nothing is stopped.
            stop = self._bridge.stop(motion_id=motion_id)
            stopped = stop.result in ("ok", "not_active")
            level = logging.INFO if stopped else logging.WARNING
            logger.log(level, "release_control by %r: stop for %s: %s %s",
                       control_source, motion_id, stop.result, stop.reason)
            if stop.result != "not_active":
                break
        with self._motions_lock:
            self._guard.release(control_source)
            if stopped:
                self._watchdog.disarm()
            else:
                logger.warning("release_control by %r: the stop was not taken; the deadman "
                               "stays armed while the motion is unfinished", control_source)
        return {"ok": True, "code": "0"}

    def capabilities_advert(self) -> dict[str, Any]:
        """The SPEC-V1 advert published on the `capabilities` stream.

        Generated from arm_api's capabilities: the registered verbs that this arm offers
        (only the always-available ones until capabilities have been read), with their safety
        tiers, plus the ``arm`` declaration. The octos bridge reads
        ``advert["commands"][*]["verb"]`` and ``advert["safety"]["heartbeat_timeout_ms"]``.
        """
        return declarations.capabilities_advert(
            self.robot_id, self.heartbeat_timeout_ms, self._view().capabilities, self._verbs
        )

    def _verb_get_capabilities(self) -> dict[str, Any]:
        return {"ok": True, "code": "0", "data": self.capabilities_advert()}

    # ---- motion and gripper verbs ----

    def _verb_move_to_named(self, *, name: Any = None, dry_run: Any = None,
                            control_source: Any = None) -> dict[str, Any]:
        return self._start_motion(
            "move_named", control_source, lambda: {"name": _name(name), **_plan_only(dry_run)})

    def _verb_move_to_joint_state(self, *, joints: Any = None, dry_run: Any = None,
                                  control_source: Any = None) -> dict[str, Any]:
        return self._start_motion(
            "move_joints", control_source, lambda: {**_joints(joints), **_plan_only(dry_run)})

    def _verb_move_to_pose(self, *, pose: Any = None, position: Any = None,
                           orientation: Any = None, dry_run: Any = None,
                           control_source: Any = None) -> dict[str, Any]:
        return self._start_motion("move_pose", control_source, lambda: {
            **_pose(pose, position, orientation), **_plan_only(dry_run)})

    def _verb_move_relative(self, *, dx: Any = None, dy: Any = None, dz: Any = None,
                            direction: Any = None, distance: Any = None, dry_run: Any = None,
                            control_source: Any = None) -> dict[str, Any]:
        def fields() -> dict[str, Any]:
            delta = relative_delta(dx, dy, dz, direction, distance)
            return {**dict(zip(("dx", "dy", "dz"), delta)), **_plan_only(dry_run)}

        return self._start_motion("move_relative", control_source, fields)

    def _verb_gripper_set(self, *, position: Any = None, effort: Any = None, width: Any = None,
                          control_source: Any = None) -> dict[str, Any]:
        return self._start_motion("gripper", control_source, lambda: {
            **_gripper_position(position, width), **_effort(effort)})

    def _verb_gripper_open(self, *, effort: Any = None,
                           control_source: Any = None) -> dict[str, Any]:
        return self._start_motion("gripper_open", control_source, lambda: _effort(effort))

    def _verb_gripper_close(self, *, effort: Any = None,
                            control_source: Any = None) -> dict[str, Any]:
        return self._start_motion("gripper_close", control_source, lambda: _effort(effort))

    def _verb_motion_stop(self, /, **unknown: object) -> dict[str, Any]:
        # Never refused by the node: unknown params are ignored, and neither the node's latch nor
        # the controller slot matters. arm_api's stop without a motion_id is always sent and holds
        # both the arm and the gripper; the motions it ends answer "motion canceled: user".
        if unknown:
            logger.warning("motion.stop: ignoring params %s", sorted(unknown))
        assert self._bridge is not None
        reply = self._bridge.stop()
        if not reply.ok:
            return refusal("stop", reply)
        return {"ok": True, "code": "0"}

    def _start_motion(self, cmd: str, control_source: Any,
                      fields: Callable[[], dict[str, Any]]) -> dict[str, Any]:
        """Send one motion or gripper command; DEFERRED once arm_api acknowledged it."""
        if self.is_estopped:
            return {"ok": False, "code": "VENDOR_ERROR",
                    "msg": f"node is estopped: {self.estop_reason}"}
        try:
            source, params = _source(control_source), fields()
        except ValueError as e:
            return {"ok": False, "code": "INVALID_PARAMS", "msg": str(e)}
        assert self._bridge is not None
        resource = "gripper" if cmd in GRIPPER_CMDS else "arm"
        motion = _Motion(motion_id="ma" + uuid.uuid4().hex[:16], holder=source)
        with self._motions_lock:
            if resource in self._motions:
                return {"ok": False, "code": "CONTROLLER_BUSY",
                        "msg": f"this node's {resource} motion has not ended yet"}
            try:
                self._guard.acquire(source)
            except ControllerBusy as e:
                return {"ok": False, "code": "CONTROLLER_BUSY", "msg": str(e)}
            self._motions[resource] = motion  # the slot is taken before the send
        sending = False
        try:
            # The arm_api run seen before the send: should arm_command restart around the send,
            # motion_outcome asks the new run whether it has the motion before calling it lost.
            instance = _instance_id(self._view())
            # Outside the lock: the round trip (and its one resend) can take two client timeouts.
            sending = True
            reply = self._bridge.move(cmd, motion_id=motion.motion_id, **params)
            if not reply.ok:
                if reply.result == UNREACHABLE and reply.sent:
                    # Neither the command nor its resend was answered, yet arm_command may have
                    # taken it (ARM_API.md "Duplicate ids"). A stop naming it acts only while it
                    # is active (and then holds the arm and the gripper); sent after the command,
                    # it also ends one that arm_command accepts late. A command that never went
                    # out (no capabilities could be read first) needs no stop.
                    stop = self._bridge.stop(motion_id=motion.motion_id)
                    logger.warning("%s %s got no acknowledgement; stop for it: %s %s",
                                   cmd, motion.motion_id, stop.result, stop.reason)
                self._settle(motion.motion_id)
                return refusal(cmd, reply)
            # Kept by this node's own motion_id: a resend that got no reply either has none.
            instance = instance or _instance_id(self._view())  # capabilities read by the send
            with self._motions_lock:
                motion.instance_id, motion.record = instance, reply.motion
                # Heartbeats wait behind this thread during the send, so the deadman may have
                # latched the node meanwhile (only it can: the verbs run one at a time).
                latched = self.is_estopped
                if latched:
                    motion.deadman = True
                else:  # watch the caller while a motion of theirs is unfinished
                    self._watchdog.heartbeat()  # first: a tick must never see it armed with an old one
                    self._watchdog.arm()
            if latched:
                stop = self._bridge.stop(motion_id=motion.motion_id)
                logger.warning("%s %s was acknowledged after the node latched (%s); stop for it: %s %s",
                               cmd, motion.motion_id, self.estop_reason, stop.result, stop.reason)
        except BaseException:
            # No reply will be made for this motion: forget it (slot and deadman), and stop it in
            # case the command went out (a stop naming it acts only while it is active).
            if sending:
                try:
                    stop = self._bridge.stop(motion_id=motion.motion_id)
                    logger.warning("%s %s failed in the node; stop for it: %s %s",
                                   cmd, motion.motion_id, stop.result, stop.reason)
                except Exception:
                    logger.exception("%s %s: the stop for it failed", cmd, motion.motion_id)
            self._settle(motion.motion_id)
            raise
        return {"code": "DEFERRED", "data": {"motion_id": motion.motion_id}}

    def _find(self, motion_id: str) -> _Motion | None:
        with self._motions_lock:
            return next((m for m in self._motions.values() if m.motion_id == motion_id), None)

    def _settle(self, motion_id: str) -> _Motion | None:
        """Forget an unfinished motion: free the slot when its holder has no other one, and
        disarm the deadman when no motion is left."""
        with self._motions_lock:
            resource = next((r for r, m in self._motions.items() if m.motion_id == motion_id),
                            None)
            if resource is None:
                return None
            motion = self._motions.pop(resource)
            if all(m.holder != motion.holder for m in self._motions.values()):
                self._guard.release(motion.holder)
            if not self._motions:
                self._watchdog.disarm()
            return motion

    def motion_outcome(self, motion_id: str) -> dict[str, Any] | None:
        """The reply for this node's motion: None while it runs, the SPEC result once it is
        final (which ends the node's bookkeeping for it: slot and deadman).

        The record comes from the latest status, else from the acknowledgement, else from a
        ``motion`` lookup (the status shows only the latest record of each resource). When
        arm_api restarted and the new run does not know the motion, it is lost: answered at once.
        """
        motion = self._find(motion_id)
        if motion is None:
            return {"ok": False, "code": "VENDOR_ERROR",
                    "msg": f"no unfinished motion {motion_id} on this node"}
        assert self._bridge is not None
        view = self._view()
        record = view.record(motion_id)
        if record is None and motion.record and motion.record.get("state") in FINAL_STATES:
            record = motion.record
        if record is None and view.connected:
            found = self._bridge.lookup(motion_id)
            record = found.motion if found.ok else None
            current = _instance_id(view)
            if (found.result == "not_found" and motion.instance_id and current
                    and current != motion.instance_id):
                self._settle(motion_id)
                return {"ok": False, "code": "VENDOR_ERROR",
                        "msg": f"arm_command restarted: motion {motion_id} is lost"}
        if record is None or record.get("state") not in FINAL_STATES:
            return None
        settled = self._settle(motion_id) or motion
        result = outcome(record, deadman=settled.deadman)
        if result["ok"]:
            live = view.connected
            joints = (view.part("joints") or {}) if live else {}
            result["data"].update(
                joint_positions=joints.get("positions"),
                tool_pose=_pick(view.part("tool_pose"), _POSE_FIELDS) if live else None,
            )
        return result

    def abandon_motion(self, motion_id: str) -> dict[str, Any]:
        """No final record by the reply deadline: send stop and answer BRIDGE_TIMEOUT."""
        assert self._bridge is not None
        msg = f"motion {motion_id} did not end within {self.reply_deadline_s():g} s"
        data: dict[str, Any] = {"motion_id": motion_id}
        if self._find(motion_id) is not None:
            try:
                stop = self._bridge.stop()
            finally:  # forgotten even when the stop fails: the next poll answers it at once
                self._settle(motion_id)
            msg += f"; the node sent stop: {stop.result}"
            data["stop"] = stop.result
        return {"ok": False, "code": "BRIDGE_TIMEOUT", "msg": msg, "data": data}

    def stop_unfinished(self) -> list[str]:
        """Best effort, when the node stops: a stop naming each unfinished motion of the node, so
        that none runs on unwatched. Returns their motion ids.

        A stop naming a motion acts only while that motion is active, and then holds the arm and
        the gripper; one that has ended answers ``not_active`` and the next one is tried."""
        with self._motions_lock:
            ids = [m.motion_id for r in ("arm", "gripper")
                   if (m := self._motions.get(r)) is not None]
        if self._bridge is None:
            return ids
        for motion_id in ids:  # outside the lock: a round trip, and its one resend
            try:
                stop = self._bridge.stop(motion_id=motion_id)
            except Exception:
                logger.exception("node stopping: the stop for %s failed", motion_id)
                continue
            level = logging.INFO if stop.result in ("ok", "not_active") else logging.WARNING
            logger.log(level, "node stopping: stop for %s: %s %s",
                       motion_id, stop.result, stop.reason)
            if stop.result != "not_active":
                break
        return ids

    def reply_deadline_s(self) -> float:
        """How long a motion's reply may wait: MOTION_REPLY_DEADLINE_S, else arm_api's
        ``limits.motion_timeout_s`` plus 5 s, else 35 s."""
        try:
            seconds = float(os.environ.get("MOTION_REPLY_DEADLINE_S", "nan"))
        except ValueError:
            seconds = math.nan
        if math.isfinite(seconds) and seconds > 0:
            return seconds
        limits = (self._view().capabilities or {}).get("limits")
        try:
            timeout = _number((limits or {}).get("motion_timeout_s"), "motion_timeout_s")
        except (AttributeError, ValueError):
            return DEFAULT_REPLY_DEADLINE_S
        return timeout + REPLY_MARGIN_S if timeout > 0 else DEFAULT_REPLY_DEADLINE_S

    # ---- state ----

    def _verb_state_describe(self) -> dict[str, Any]:
        view = self._view()
        if view.capabilities is None:
            why = f": {view.error}" if view.error else " yet"
            return {"ok": False, "code": "VENDOR_ERROR",
                    "msg": f"no capabilities from arm_api{why}"}
        return {"ok": True, "code": "0", "data": declarations.arm_declaration(view.capabilities)}

    def _verb_state_get(self) -> dict[str, Any]:
        return {"ok": True, "code": "0", "data": self._state()}

    def poll_arm(self) -> None:
        """One arm_api status poll (the runtime calls this at 5 Hz)."""
        if self._bridge is not None:
            self._bridge.poll()
            self.observe_arm()

    def observe_arm(self) -> None:
        """Report a latch of arm_api's gate that the node did not cause (a person at the robot,
        the arm's own controller) as one ``estop`` safety event per latch."""
        view = self._view()
        gate = (view.part("gate") or {}) if view.connected else {}
        if gate.get("latched") is False:
            self._arm_latch_seen = False
        elif gate.get("latched") is True and not self._arm_latch_seen:
            self._arm_latch_seen = True
            # The node sends estop only after latching itself: no node latch, not its estop.
            if not self.is_estopped:
                self._queue_safety_event({"kind": "estop", "source": "arm_api",
                                          "robot_id": self.robot_id, "reason": _arm_latch(gate)})

    def _state(self) -> dict[str, Any]:
        """The node's state: arm parts from the latest status while arm_api is connected."""
        view = self._view()
        live = view.connected

        def part(name: str) -> dict[str, Any] | None:
            return view.part(name) if live else None

        joints = part("joints") or {}
        gate = part("gate") or {}
        estopped, estop_reason = self.is_estopped, self.estop_reason
        if not estopped and gate.get("latched") is True:
            estopped, estop_reason = True, _arm_latch(gate)
        return {
            "robot_id": self.robot_id,
            "joint_names": joints.get("names"),
            "joint_positions": joints.get("positions"),
            "tool_pose": _pick(part("tool_pose"), _POSE_FIELDS),
            "gripper": _pick(part("gripper"), ("position", "state", "fault")),
            "motion": _pick(part("motion"), _MOTION_FIELDS),
            "gripper_motion": _pick(part("gripper_motion"), _MOTION_FIELDS),
            "estopped": estopped,
            "estop_reason": estop_reason,
            "controller_holder": self._guard.holder,
            "arm_api": view.summary(),
        }

    # ---- streams ----

    def state_snapshot(self) -> dict[str, Any]:
        """The state for the 5 Hz state stream, stamped with the next `seq` (from 1)."""
        with self._seq_lock:
            self._state_seq += 1
            seq = self._state_seq
        return {"seq": seq, **self._state()}

    def drain_safety_events(self) -> list[dict[str, Any]]:
        """Drain and return all queued safety events."""
        with self._seq_lock:
            out, self._safety_events = self._safety_events, []
        return out
