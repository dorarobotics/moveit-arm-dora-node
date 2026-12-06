"""Dora runtime for MoveItArmNode — the piece that makes it a runnable dora node.

Kept separate from node.py so the verb logic stays import-light and unit-testable
without a dora runtime. The loop here is verifiable too: `handle_request`,
`on_event`, `publish_state_once`, `tick_watchdog_once` and `poll_arm_once` all run
against a ``DoraNodeLike`` fake plus the real ``DoraMoveitArmBridge`` talking to
``fake_arm_api`` over UDP. Only `main()` touches the real `dora.Node()` (needs a
running dora daemon) and is the single unverified-by-unit-test seam.

dora-moveit integration: no dora topics. dora-moveit's ``arm_command`` runs in its own
dataflow and serves arm_api 1.0 on loopback UDP; verbs reach its application port
through the node's ArmBridge (``DORA_MOVEIT_ARM_API``, default ``127.0.0.1:9989``).
The only dora input is ``cmd_request``. cmd_request events arrive serially on the
main thread; three daemon workers publish the ``state`` stream (5 Hz), tick the
watchdog (10 Hz) and poll arm_api's status (5 Hz), publishing the ``capabilities``
advert again whenever it changes.

A motion or gripper verb gets no ``cmd_response`` from the event thread: once arm_api
has acknowledged the motion, the runtime keeps the request as a ``PendingOp`` and the
status worker sends its response, echoing the request's ``request_id``, when the
motion has ended (or its reply deadline has passed).

When the node stops (dora's STOP, Ctrl-C, an error that ends the loop), the runtime sends a stop
naming each unfinished motion of the node and answers the replies still waiting
(``VENDOR_ERROR`` "node stopping") before it joins the workers.
"""
from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Protocol

import pyarrow as pa

from moveit_arm_node._envelope import (
    CmdRequest,
    InvalidEnvelope,
    build_cmd_response,
    error_response_for_raw,
    parse_cmd_request,
)
from moveit_arm_node.arm_api import DEFAULT_ADDR, ArmApiClient, parse_addr
from moveit_arm_node.arm_bridge import DoraMoveitArmBridge
from moveit_arm_node.node import MOTION_STOP, MoveItArmNode

logger = logging.getLogger(__name__)

STATE_PERIOD_S = 0.2  # 5 Hz state stream
WATCHDOG_PERIOD_S = 0.1  # 10 Hz watchdog tick
STATUS_PERIOD_S = 0.2  # 5 Hz arm_api status poll
OPERATOR_PORT = 9988  # arm_api's default operator port (ARM_API_OPERATOR_PORT overrides it)
# A verb can wait for up to four reply timeouts on the event thread (a move, its resend, a stop
# naming it and that stop's resend): longer ones would hold heartbeats back for too long.
MAX_ARM_API_TIMEOUT_S = 10.0
# Verbs never refused for their params: params that are not an object are taken as none.
_NEVER_REFUSED = frozenset({"robot.estop", MOTION_STOP})


class DoraNodeLike(Protocol):
    def send_output(self, output_id: str, data: Any) -> None: ...


@dataclass
class PendingOp:
    """A motion verb whose cmd_response waits for the end of its motion."""

    request: CmdRequest
    motion_id: str
    started: float  # time.monotonic() when the reply was deferred


def _decode_value(value: Any) -> Any:
    """Decode a dora INPUT value (pyarrow array of one JSON item) to a Python
    object (a dict for cmd_request envelopes)."""
    try:
        decoded = value.to_pylist() if hasattr(value, "to_pylist") else list(value)
    except Exception:
        logger.exception("failed to read dora input value")
        return None
    if not decoded:
        return None
    first = decoded[0]
    if isinstance(first, str):
        try:
            return json.loads(first)
        except ValueError:
            logger.exception("failed to decode JSON value")
            return None
    return first


def _emit(dora_node: DoraNodeLike, output_id: str, payload: Any) -> None:
    dora_node.send_output(output_id, pa.array([json.dumps(payload)]))


def _response(req: CmdRequest, result: dict[str, Any]) -> dict[str, Any]:
    return build_cmd_response(
        req,
        ok=bool(result.get("ok", False)),
        code=str(result.get("code", "0")),
        data=result.get("data"),
        msg=str(result.get("msg", "")),
    )


def _as_event_dict(event: Any) -> dict[str, Any]:
    """Normalize a dora event to a dict.

    The custom dora fork yields dict events; stock ``dora-rs`` yields a
    subscript-only ``PyEvent`` (no ``.get``). Coerce the latter so the event
    loop works on both. Dicts pass through unchanged.
    """
    if isinstance(event, dict):
        return event
    out: dict[str, Any] = {}
    for key in ("type", "id", "value", "metadata", "error"):
        try:
            out[key] = event[key]
        except Exception:  # noqa: BLE001
            out[key] = None
    return out


class MoveItArmRuntime:
    """Binds a MoveItArmNode to a dora node: dispatches cmd_request → cmd_response,
    polls arm_api's status, and streams the advert, state and safety events."""

    def __init__(self, node: MoveItArmNode) -> None:
        self._node = node
        self._started = False
        self._dora_node: DoraNodeLike | None = None  # the node given to start()
        self._stop_event = threading.Event()
        self._workers: list[threading.Thread] = []
        self._advert: dict[str, Any] | None = None  # the advert last published
        self._advert_lock = threading.Lock()
        self._pending: dict[str, PendingOp] = {}  # motion_id -> the request waiting for it
        self._pending_lock = threading.Lock()  # held briefly, by the event thread too
        self._resolve_lock = threading.Lock()  # one resolver at a time (it does network calls)
        # Two workers send safety events: each drains and sends under this lock, so that the
        # events go out in `seq` order.
        self._safety_lock = threading.Lock()

    # ---- request handling (dict in, dict out; a motion's response is withheld) ----

    def handle_request(self, envelope: dict[str, Any]) -> dict[str, Any] | None:
        """The cmd_response to one cmd_request envelope (None: no response to publish now;
        a motion's response is sent by `poll_arm_once` when the motion has ended).

        Never raises for a request: params that are not a JSON object are refused
        (``INVALID_PARAMS``), except by ``robot.estop`` and ``motion.stop``, which take them as
        none; a handler that fails answers ``VENDOR_ERROR``."""
        params = envelope.get("params")
        odd_params = params is not None and not isinstance(params, dict)
        try:
            req = parse_cmd_request({**envelope, "params": None} if odd_params else envelope)
        except InvalidEnvelope as exc:
            return error_response_for_raw(envelope, "INVALID_PARAMS", str(exc))
        if odd_params:
            what = type(params).__name__
            if req.verb not in _NEVER_REFUSED:
                return _response(req, {"ok": False, "code": "INVALID_PARAMS",
                                       "msg": f"params must be a JSON object, not {what}"})
            logger.warning("%s: params is %s, not an object: taken as none", req.verb, what)
        try:
            result = self._node.dispatch(req.verb, req.params)
        except Exception as exc:  # no handler error may end the event loop
            logger.exception("%s failed", req.verb)
            return _response(req, {"ok": False, "code": "VENDOR_ERROR",
                                   "msg": f"{req.verb} failed in the node: {exc!r}"})
        if result.get("code") == "DEFERRED":
            # The node keeps the motion until its outcome is asked for, so a motion that is
            # already final here (or that a poll saw end meanwhile) is still answered.
            motion_id = str(result["data"]["motion_id"])
            with self._pending_lock:
                self._pending[motion_id] = PendingOp(req, motion_id, time.monotonic())
            return None
        return _response(req, result)

    # ---- dora event loop ----

    def on_event(self, event: Any, dora_node: DoraNodeLike) -> bool:
        """Process one dora event. Returns False when the loop should stop."""
        event = _as_event_dict(event)
        etype = event.get("type")
        if etype == "STOP":
            return False
        if etype != "INPUT" or event.get("id") != "cmd_request":
            return True
        envelope = _decode_value(event.get("value"))
        if not isinstance(envelope, dict):
            return True
        target = envelope.get("target")
        if target is not None and target != self._node.robot_id:
            return True
        response = self.handle_request(envelope)
        if response is not None:
            _emit(dora_node, "cmd_response", response)
        return True

    # ---- streams (one-shot; exposed for deterministic testing) ----

    def publish_state_once(self, dora_node: DoraNodeLike) -> None:
        _emit(dora_node, "state", self._node.state_snapshot())
        self._emit_safety_events(dora_node)

    def tick_watchdog_once(self, dora_node: DoraNodeLike) -> None:
        # A fired deadman queues a safety event; relay it promptly.
        self._node.tick_watchdog()
        self._emit_safety_events(dora_node)

    def _emit_safety_events(self, dora_node: DoraNodeLike) -> None:
        with self._safety_lock:
            for ev in self._node.drain_safety_events():
                _emit(dora_node, "safety_event", ev)

    def poll_arm_once(self, dora_node: DoraNodeLike) -> None:
        """Poll arm_api's status; answer the motions that ended; publish the advert again
        when it changed (capabilities read for the first time, arm_api restarted, ...)."""
        self._node.poll_arm()
        self._resolve_pending(dora_node)
        self._publish_advert(dora_node, always=False)

    def _resolve_pending(self, dora_node: DoraNodeLike) -> None:
        """Send the cmd_response of every waiting motion that is final, lost, or past the
        reply deadline (the node then sends stop). Each response is sent once.

        Each op is resolved on its own: one that raises is logged and left for the next poll,
        and the others are answered all the same."""
        # Held across the lookups and stops on purpose: only the resolver takes this lock, and
        # it is what keeps two resolvers from answering the same op twice.
        with self._resolve_lock:
            with self._pending_lock:
                ops = list(self._pending.values())
            for op in ops:
                try:
                    result = self._outcome(op)
                except Exception:
                    logger.exception("motion %s: its reply could not be resolved", op.motion_id)
                    continue
                if result is None:
                    continue
                with self._pending_lock:
                    del self._pending[op.motion_id]
                _emit(dora_node, "cmd_response", _response(op.request, result))

    def _outcome(self, op: PendingOp) -> dict[str, Any] | None:
        """The reply for ``op``: its motion's outcome, or BRIDGE_TIMEOUT past the deadline (even
        when the outcome cannot be read), or None to ask again at the next poll."""
        result = None
        try:
            result = self._node.motion_outcome(op.motion_id)
        except Exception:
            logger.exception("motion %s: its outcome could not be read", op.motion_id)
        if result is None and time.monotonic() - op.started > self._node.reply_deadline_s():
            try:
                result = self._node.abandon_motion(op.motion_id)
            except Exception as exc:  # the node has forgotten the motion all the same
                logger.exception("motion %s: the stop at its reply deadline failed", op.motion_id)
                result = {"ok": False, "code": "BRIDGE_TIMEOUT",
                          "msg": f"motion {op.motion_id} did not end within the reply deadline; "
                                 f"the node's stop failed: {exc!r}",
                          "data": {"motion_id": op.motion_id}}
        return result

    def _publish_advert(self, dora_node: DoraNodeLike, *, always: bool) -> None:
        # Built under the lock, so a slower thread can never publish an older advert last.
        with self._advert_lock:
            advert = self._node.capabilities_advert()
            if not always and advert == self._advert:
                return
            self._advert = advert
            _emit(dora_node, "capabilities", advert)
        if not always:
            logger.info("capabilities advert changed: %d verbs, arm %s",
                        len(advert["commands"]), (advert["arm"] or {}).get("instance_id"))

    # ---- lifecycle ----

    def start(self, dora_node: DoraNodeLike) -> None:
        if self._started:
            return
        self._dora_node = dora_node
        self._publish_advert(dora_node, always=True)
        self._stop_event.clear()
        self._workers = [
            threading.Thread(
                target=self._state_loop, args=(dora_node,),
                name="moveit-arm-state-loop", daemon=True,
            ),
            threading.Thread(
                target=self._watchdog_loop, args=(dora_node,),
                name="moveit-arm-watchdog-loop", daemon=True,
            ),
            threading.Thread(
                target=self._status_loop, args=(dora_node,),
                name="moveit-arm-arm-api-status", daemon=True,
            ),
        ]
        for t in self._workers:
            t.start()
        self._started = True

    def stop(self) -> None:
        """Stop the runtime without leaving a motion unwatched: the node's unfinished motions are
        stopped (best effort) and the replies still waiting are answered ``VENDOR_ERROR`` "node
        stopping" before the workers are joined. Never raises."""
        self._stop_event.set()
        try:
            self._node.stop_unfinished()
        except Exception:
            logger.exception("stopping the unfinished motions failed")
        self._answer_pending("node stopping")
        for t in self._workers:
            t.join(timeout=2.0)
        self._workers = []
        self._started = False

    def _answer_pending(self, msg: str) -> None:
        """Answer every reply still waiting with ``VENDOR_ERROR`` ``msg``, through the dora node
        given to start(), if it can still send."""
        dora_node = self._dora_node
        if dora_node is None:
            return
        with self._resolve_lock:  # after any resolver: each reply is sent once
            with self._pending_lock:
                ops, self._pending = list(self._pending.values()), {}
            for op in ops:
                result = {"ok": False, "code": "VENDOR_ERROR", "msg": msg,
                          "data": {"motion_id": op.motion_id}}
                try:
                    _emit(dora_node, "cmd_response", _response(op.request, result))
                except Exception:
                    logger.exception("could not answer %s (motion %s): %s",
                                     op.request.request_id, op.motion_id, msg)

    def _state_loop(self, dora_node: DoraNodeLike) -> None:
        while not self._stop_event.wait(STATE_PERIOD_S):
            try:
                self.publish_state_once(dora_node)
            except Exception:
                logger.exception("state loop iteration failed")

    def _watchdog_loop(self, dora_node: DoraNodeLike) -> None:
        while not self._stop_event.wait(WATCHDOG_PERIOD_S):
            try:
                self.tick_watchdog_once(dora_node)
            except Exception:
                logger.exception("watchdog loop iteration failed")

    def _status_loop(self, dora_node: DoraNodeLike) -> None:
        while not self._stop_event.wait(STATUS_PERIOD_S):
            try:
                self.poll_arm_once(dora_node)
            except Exception:
                logger.exception("arm_api status poll failed")


def _env_int(name: str, default: int, low: int, high: int | None, what: str) -> int:
    """An integer setting in ``low..high``; SystemExit naming it otherwise."""
    text = os.environ.get(name, str(default))
    try:
        value: int | None = int(text)
    except ValueError:
        value = None
    if value is None or value < low or (high is not None and value > high):
        raise SystemExit(f"{name} must be {what}, got {text!r}")
    return value


def _env_timeout_s() -> float:
    name = "DORA_MOVEIT_ARM_API_TIMEOUT_S"
    text = os.environ.get(name, "1.0")
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not (math.isfinite(value) and 0.0 < value <= MAX_ARM_API_TIMEOUT_S):
        raise SystemExit(f"{name} must be a number of seconds, more than 0 and at most "
                         f"{MAX_ARM_API_TIMEOUT_S:g}, got {text!r}")
    return value


def build_node_from_env() -> MoveItArmNode:
    """Construct + fully install a MoveItArmNode (talking to arm_api) from env.

    Refuses to start (SystemExit, naming the setting) on an address that is not IPv4 loopback
    or that is arm_api's operator port, and on any setting out of range: an operator port that
    is not 1..65535, a reply timeout that is not more than 0 and at most 10 s, a heartbeat
    timeout that is not an integer >= 0. Opens no socket: arm_api is first contacted by the
    status poll.
    """
    robot_id = os.environ.get("ROBOT_ID")
    if not robot_id:
        raise SystemExit("ROBOT_ID env var is required")
    addr = os.environ.get("DORA_MOVEIT_ARM_API", DEFAULT_ADDR)
    try:
        _host, port = parse_addr(addr)
    except ValueError as exc:
        raise SystemExit(f"DORA_MOVEIT_ARM_API: {exc}") from None
    operator_port = _env_int("ARM_API_OPERATOR_PORT", OPERATOR_PORT, 1, 65535,
                             "a port number, 1..65535")
    if port == operator_port:
        raise SystemExit(
            f"DORA_MOVEIT_ARM_API: port {port} is arm_api's operator port; "
            "this node talks only to the application port"
        )
    timeout_s = _env_timeout_s()
    heartbeat_timeout_ms = _env_int("HEARTBEAT_TIMEOUT_MS", 1000, 0, None,
                                    "an integer number of milliseconds >= 0 (0: no deadman)")
    if heartbeat_timeout_ms == 0:
        logger.warning("HEARTBEAT_TIMEOUT_MS=0: deadman disabled; simulation only")
    client = ArmApiClient(addr, timeout_s=timeout_s)
    node = MoveItArmNode(
        robot_id=robot_id,
        heartbeat_timeout_ms=heartbeat_timeout_ms,
        arm_bridge=DoraMoveitArmBridge(client),
    )
    node.install_common_verbs()
    node.install_state_verbs()
    node.install_motion_verbs()
    node.install_gripper_verbs()
    logger.info("moveit-arm %s: arm_api 1.0 application port at %s", robot_id, client.addr)
    return node


def main() -> int:
    """Dora entry point. Imports dora lazily so Mode C / unit tests never need it."""
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "INFO"))
    runtime = MoveItArmRuntime(build_node_from_env())
    from dora import Node  # lazy: needs a running dora daemon

    dora_node = Node()
    try:
        runtime.start(dora_node)
        for event in dora_node:
            if not runtime.on_event(event, dora_node):
                break
    finally:
        # On dora's STOP, Ctrl-C or an error alike: no motion of the node may run on unwatched.
        runtime.stop()  # stops the unfinished motions, then joins the workers
    return 0
