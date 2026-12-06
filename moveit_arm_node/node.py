"""MoveItArmNode — SPEC-V1 verbs on top of dora-moveit's arm_api 1.0 (application port).

Verb -> arm_api, through an ``ArmBridge`` (see ``arm_bridge``):

- ``robot.estop`` -> ``estop`` (the node latches too; a person at the robot releases the arm)
- ``robot.heartbeat`` / ``robot.release_control`` / ``robot.get_capabilities`` -> node-local
- ``vendor.dora_moveit.arm.state.describe`` -> ``capabilities``, as the ``arm`` declaration
- ``vendor.dora_moveit.arm.state.get`` -> the polled ``status``, as the state snapshot

The node never sends ``release``. Its own latch lasts until the node restarts.
"""
from __future__ import annotations

import logging
import threading
from collections.abc import Callable
from typing import TYPE_CHECKING, Any, cast

from moveit_arm_node import declarations
from moveit_arm_node._watchdog import HeartbeatWatchdog
from moveit_arm_node.arm_bridge import ArmView
from moveit_arm_node.controller_guard import ControllerGuard

if TYPE_CHECKING:
    from moveit_arm_node.arm_bridge import ArmBridge, ArmReply

logger = logging.getLogger(__name__)

_P = f"vendor.{declarations.VENDOR}.arm."
STATE_DESCRIBE = _P + "state.describe"
STATE_GET = _P + "state.get"
ESTOP_REASON_MAX = 64  # arm_api's reference client cuts an estop reason to this length
_MOTION_FIELDS = ("motion_id", "cmd", "state", "phase", "reason")
_NO_BRIDGE = ArmView(status=None, age_s=None, error="no arm_api bridge", capabilities=None)


def _pick(part: dict[str, Any] | None, keys: tuple[str, ...]) -> dict[str, Any] | None:
    return None if part is None else {k: part.get(k) for k in keys}


def _arm_api_data(reply: ArmReply) -> dict[str, Any]:
    return {"arm_api_result": reply.result, "arm_api_reason": reply.reason}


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

    def _on_heartbeat_timeout(self, _t: float) -> None:
        # Heartbeats lapsed while the watchdog was armed: latch the node so that it accepts
        # no further motion, and report it on the safety_event stream.
        logger.warning("heartbeat timeout on %s: latching the node", self.robot_id)
        self.is_estopped = True
        self.estop_reason = "heartbeat_timeout"
        self._watchdog.disarm()
        self._queue_safety_event({"kind": "heartbeat_timeout", "robot_id": self.robot_id})

    def _verb_estop(self, /, *, reason: object = None, **unknown: object) -> dict[str, Any]:
        # Never refused for its params: unknown ones are ignored (`self` is positional-only,
        # so even a param named "self" lands here), a reason that is not text is turned into
        # text, and a missing or empty one reads "unspecified".
        if unknown:
            logger.warning("estop: ignoring unknown params %s", sorted(unknown))
        text = ("" if reason is None else str(reason)) or "unspecified"
        self.is_estopped = True
        self.estop_reason = text
        self._watchdog.disarm()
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
        self._guard.release(control_source)
        self._watchdog.disarm()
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
            estopped, estop_reason = True, f"arm_api:{gate.get('latch_reason') or 'estop'}"
        return {
            "robot_id": self.robot_id,
            "joint_names": joints.get("names"),
            "joint_positions": joints.get("positions"),
            "tool_pose": _pick(part("tool_pose"), ("position", "orientation", "frame")),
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
