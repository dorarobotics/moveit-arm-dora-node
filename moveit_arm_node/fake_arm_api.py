"""A toy arm_api 1.0 server for simulation and tests: a four-joint arm with an optional gripper.

Not dora-moveit: no kinematics, no planner, no safety gate. It answers arm_api 1.0 requests on a
loopback UDP port the way the ``arm_command`` app's application port does (same reply envelope,
check order, motion records and status), so clients can be tried without an arm. ``move_pose``
and ``move_relative`` move a fake tool point and succeed after 0.5 s; joint moves run at
``speed_rad_s``.

    python -m moveit_arm_node.fake_arm_api [--port 19989] [--no-gripper]

Test/simulation-only: not a runtime dependency.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import logging
import math
import re
import socket
import threading
import time
import uuid
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from typing_extensions import Self  # typing.Self needs 3.11

logger = logging.getLogger(__name__)

HOME = [0.3, -0.4, 0.6, 0.0]
READY = [0.0, 0.5, -0.5, 1.0]
JOINT_NAMES = ["j1", "j2", "j3", "j4"]
LIMIT_RAD = 2.8
POSES = {"home": HOME, "ready": READY, "safe": HOME}
MAX_STEP_M = 0.1
TOOL_MOVE_S = 0.5
HISTORY = 32
MAX_DATAGRAM = 4096
MAX_REQUESTS = 10000  # the request log keeps the latest ones, so a long run stays bounded
_ID = re.compile(r"[A-Za-z0-9_-]{1,64}")
_TOLERANCES = {
    "setpoint_expiry_s": 0.1, "stop_velocity": 0.05, "still_window_s": 0.2,
    "still_position_eps": 0.002, "stop_confirm_timeout_s": 2.0, "arrival_tolerance": 0.02,
    "arrival_settle_s": 0.2, "arrival_timeout_s": 2.0, "state_min_rate_hz": 20.0,
    "status_max_interval_s": 0.2, "upstream_lost_s": 1.0, "start_limit_tolerance": 0.05,
    "ee_timeout_s": 5.0,
}
_MOTION_COMMON = {
    "plan_only": "bool, default false",
    "motion_id": "string 1-64 of [A-Za-z0-9_-], default the request id",
    "chain": "string, the commandable chain",
}
_GRIPPER_COMMON = {
    "effort": "number 0..1, optional",
    "motion_id": "string 1-64 of [A-Za-z0-9_-], default the request id",
}
_BOTH = ["app", "operator"]
_COMMANDS: dict[str, tuple[list[str], dict[str, str]]] = {
    "capabilities": (_BOTH, {}),
    "status": (_BOTH, {}),
    "motion": (_BOTH, {"motion_id": "string 1-64 of [A-Za-z0-9_-], required"}),
    "move_named": (_BOTH, {"name": "string, a named pose, required", **_MOTION_COMMON}),
    "move_joints": (_BOTH, {"positions": "list of numbers (rad) in description order",
                            "joints": "object {joint name: rad}, instead of positions",
                            **_MOTION_COMMON}),
    "move_pose": (_BOTH, {"position": "[x, y, z] metres, base frame, required",
                          "orientation": "[x, y, z, w] quaternion, optional", **_MOTION_COMMON}),
    "move_relative": (_BOTH, {"dx": "number (m), base frame, default 0",
                              "dy": "number (m), base frame, default 0",
                              "dz": "number (m), base frame, default 0", **_MOTION_COMMON}),
    "gripper": (_BOTH, {"position": "number 0..1, required", **_GRIPPER_COMMON}),
    "gripper_open": (_BOTH, dict(_GRIPPER_COMMON)),
    "gripper_close": (_BOTH, dict(_GRIPPER_COMMON)),
    "stop": (_BOTH, {"motion_id": "string, an active motion, optional"}),
    "estop": (_BOTH, {"reason": "string, optional"}),
    "release": (["operator"], {}),
}
_ARM_CMDS = ("move_named", "move_joints", "move_pose", "move_relative")
_GRIPPER_CMDS = ("gripper", "gripper_open", "gripper_close")


def _num(v: Any) -> bool:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return False
    try:
        return math.isfinite(v)
    except OverflowError:
        return False


def _nums(v: Any, n: int | None = None) -> bool:
    return isinstance(v, list) and (n is None or len(v) == n) and all(_num(x) for x in v)


def _bad_field(r: dict[str, Any]) -> str | None:
    """Why ``r`` (a dict with a known ``cmd``) is a bad_request, or None."""
    cmd = r["cmd"]

    def has(k: str) -> bool:
        return r.get(k) is not None

    def typed(k: str, ok: Any, required: bool = False) -> str | None:
        if not has(k):
            return f"missing {k}" if required else None
        return None if ok(r[k]) else f"{k} has the wrong type"

    ident = lambda v: isinstance(v, str) and _ID.fullmatch(v) is not None
    checks = [typed("id", ident)]
    if cmd == "motion" or cmd in _ARM_CMDS or cmd in _GRIPPER_CMDS or cmd == "stop":
        checks.append(typed("motion_id", ident, cmd == "motion"))
    if cmd in _ARM_CMDS:
        checks += [typed("plan_only", lambda v: isinstance(v, bool)),
                   typed("chain", lambda v: isinstance(v, str))]
    if cmd == "move_named":
        checks.append(typed("name", lambda v: isinstance(v, str), True))
    elif cmd == "move_joints":
        if has("positions") == has("joints"):
            return "exactly one of positions and joints is required"
        checks += [typed("positions", _nums),
                   typed("joints", lambda v: isinstance(v, dict) and all(_num(x) for x in v.values()))]
    elif cmd == "move_pose":
        checks += [typed("position", lambda v: _nums(v, 3), True),
                   typed("orientation", lambda v: _nums(v, 4))]
    elif cmd == "move_relative":
        checks += [typed(k, _num) for k in ("dx", "dy", "dz")]
    elif cmd == "gripper":
        checks.append(typed("position", _num, True))
    if cmd in _GRIPPER_CMDS:
        checks.append(typed("effort", _num))
    return next((c for c in checks if c), None)


class FakeArmApi:
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        *,
        robot: str = "fake_arm",
        gripper: bool = True,
        operator_port: int = 19988,
        speed_rad_s: float = 2.0,
        auto_step: bool = True,
    ) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self.robot = robot
        self.gripper = gripper
        self.operator_port = operator_port
        self.speed_rad_s = speed_rad_s
        self.auto_step = auto_step
        # controls a test may set
        self.app_port_off = False
        self.version = "1.0"
        self.gate_fresh = True
        self.fail_next: str | None = None  # the next arm motion ends ABORTED with this reason
        self.gripper_blocks = False  # a gripper motion stops short and holds: result "blocked"
        # views
        self.requests: list[dict[str, Any]] = []  # the latest requests received, for tests
        self.max_requests = MAX_REQUESTS
        self._lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None
        self._reset()

    def _reset(self) -> None:
        self.instance_id = str(uuid.uuid4())
        self.joints = list(HOME)
        self.latched = False
        self._latch_reason: str | None = None
        self._tool = [0.3, 0.0, 0.5]
        self._grip = 1.0
        self._records: dict[str, dict[str, Any]] = {}
        self._runs: dict[str, dict[str, Any]] = {}  # active motion per resource
        self._latest: dict[str, str] = {}  # newest motion id per resource
        self._seq = 0
        self._stops = 0

    @property
    def port(self) -> int:
        return int(self._sock.getsockname()[1])

    @property
    def addr(self) -> str:
        host, port = self._sock.getsockname()
        return f"{host}:{port}"

    @property
    def records(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            return {k: self._public(v) for k, v in self._records.items()}

    # ---- lifecycle ----

    def start(self) -> Self:
        self._running = True
        self._thread = threading.Thread(target=self._serve, name="fake-arm-api", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._sock.close()

    def __enter__(self) -> Self:
        self.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.stop()

    def _serve(self) -> None:
        last = time.monotonic()
        self._sock.settimeout(0.02)
        while self._running:
            try:
                raw, peer = self._sock.recvfrom(65536)
            except TimeoutError:
                raw = b""
            except OSError:
                break
            if raw:
                try:
                    self._sock.sendto(json.dumps(self.handle_raw(raw)).encode(), peer)
                except OSError:
                    pass
            now = time.monotonic()
            if self.auto_step:
                self.step(now - last)
            last = now

    # ---- the interface (the application port) ----

    def handle_raw(self, raw: bytes) -> dict[str, Any]:
        if len(raw) > MAX_DATAGRAM:  # nothing is done, not even an estop
            return self._reply(None, "bad_request", f"datagram longer than {MAX_DATAGRAM} bytes")
        try:
            request = json.loads(raw.decode("utf-8"),
                                 parse_constant=lambda t: (_ for _ in ()).throw(ValueError(t)))
        except ValueError:  # includes UnicodeDecodeError
            request = None
        if not isinstance(request, dict):
            return self._reply(None, "bad_request", "not a JSON object")
        return self.handle(request)

    def handle(self, request: dict[str, Any]) -> dict[str, Any]:
        """The reply to one application-port request."""
        with self._lock:
            self.requests.append(dict(request))
            if len(self.requests) > self.max_requests:
                del self.requests[: len(self.requests) - self.max_requests]
            return self._dispatch(request)

    def _reply(self, req: dict[str, Any] | None, result: str, reason: str = "",
               **fields: Any) -> dict[str, Any]:
        rid = cmd = None
        if req is not None:
            if isinstance(req.get("id"), str) and _ID.fullmatch(req["id"]):
                rid = req["id"]
            if isinstance(req.get("cmd"), str):
                cmd = req["cmd"][:32]
        reply: dict[str, Any] = {"v": 1, "id": rid, "cmd": cmd, "result": result,
                                 "reason": reason, "ok": result == "ok"}
        reply.update(fields)
        return reply

    def _dispatch(self, req: dict[str, Any]) -> dict[str, Any]:
        cmd = req.get("cmd")
        if not isinstance(cmd, str) or cmd not in _COMMANDS:
            return self._reply(req, "bad_request", "unknown cmd")
        if cmd == "estop":  # never refused
            self._estop("estop")
            return self._reply(req, "ok")
        why = _bad_field(req)
        if why:
            return self._reply(req, "bad_request", why)
        if cmd == "release":
            return self._reply(req, "not_allowed", "release belongs to the people at the robot")
        if cmd == "capabilities":
            return self._reply(req, "ok", capabilities=self._capabilities())
        if cmd == "status":
            return self._reply(req, "ok", status=self._status())
        if cmd == "motion":
            rec = self._records.get(req["motion_id"])
            if rec is None:
                return self._reply(req, "not_found", "no such motion in the history")
            return self._reply(req, "ok", motion=self._public(rec))
        if cmd == "stop":
            mid = req.get("motion_id")
            if mid is not None and mid not in [r["motion_id"] for r in self._runs.values()]:
                return self._reply(req, "not_active", "no active motion has this motion_id")
            self._stops += 1
            self._end_all("CANCELED", "user")
            return self._reply(req, "ok")
        if not self.gate_fresh:
            return self._reply(req, "gate_unknown", "no gate_status in the last 2.0 s")
        if self.latched:
            return self._reply(req, "estop_active", self._latch_reason or "the gate is latched")
        resource = "arm" if cmd in _ARM_CMDS else "gripper"
        if resource in self._runs:
            return self._reply(req, "busy", f"{resource} motion is active")
        mid = req.get("motion_id") or req.get("id")
        if mid is None:
            base = f"m{int(time.time() * 1000) % 10**8}"
            mid, n = base, 1
            while mid in self._records:
                n += 1
                mid = f"{base}-{n}"
        elif mid in self._records:
            return self._reply(req, "refused", "duplicate_motion_id")
        refusal = self._arm_motion(req, mid) if resource == "arm" else self._gripper_motion(req, mid)
        if refusal:
            return self._reply(req, "refused", refusal)
        self._seq += 1  # accepted motions only
        return self._reply(req, "ok", motion_id=mid)

    # ---- motions ----

    def _add(self, rec: dict[str, Any], run: dict[str, Any] | None) -> None:
        self._records[rec["motion_id"]] = rec
        self._latest[rec["resource"]] = rec["motion_id"]
        if run is not None:
            self._runs[rec["resource"]] = run
        while len(self._records) > HISTORY:
            old = next((k for k, v in self._records.items() if v["state"] != "ACTIVE"), None)
            if old is None:
                break
            del self._records[old]

    def _new_record(self, mid: str, cmd: str, resource: str, plan_only: bool = False) -> dict[str, Any]:
        return {"motion_id": mid, "cmd": cmd, "resource": resource, "state": "ACTIVE",
                "phase": "executing", "plan_only": plan_only, "executed": False, "reason": "",
                "_t0": time.monotonic()}

    @staticmethod
    def _public(rec: dict[str, Any]) -> dict[str, Any]:
        out = {k: copy.deepcopy(v) for k, v in rec.items() if not k.startswith("_")}
        out["age_s"] = round(time.monotonic() - rec["_t0"], 3)
        return out

    def _arm_motion(self, r: dict[str, Any], mid: str) -> str | None:
        cmd = r["cmd"]
        if r.get("chain") not in (None, "main"):
            return "bad_params"
        target = list(self.joints)
        tool = list(self._tool)
        if cmd == "move_named":
            if r["name"] not in POSES:
                return "unknown_name"
            target = list(POSES[r["name"]])
        elif cmd == "move_joints":
            if r.get("positions") is not None:
                if len(r["positions"]) != len(JOINT_NAMES):
                    return "bad_params"
                target = [float(v) for v in r["positions"]]
            else:
                if set(r["joints"]) != set(JOINT_NAMES):
                    return "bad_params"
                target = [float(r["joints"][n]) for n in JOINT_NAMES]
            if any(abs(v) > LIMIT_RAD for v in target):
                return "limits"
        elif cmd == "move_pose":
            q = r.get("orientation")
            if q is not None and not math.sqrt(sum(float(x) ** 2 for x in q)) > 1e-9:
                return "bad_params"
            tool = [float(v) for v in r["position"]]
        else:
            delta = [float(r.get(k) or 0.0) for k in ("dx", "dy", "dz")]
            if math.sqrt(sum(d * d for d in delta)) > MAX_STEP_M:
                return "step_too_long"
            tool = [a + d for a, d in zip(tool, delta)]
            if not any(delta):
                target = list(self.joints)
        plan_only = r.get("plan_only") is True
        rec = self._new_record(mid, cmd, "arm", plan_only)
        change = max(abs(a - b) for a, b in zip(target, self.joints))
        duration = change / self.speed_rad_s if cmd in ("move_named", "move_joints") else TOOL_MOVE_S
        rec["plan"] = {"duration_s": round(duration, 3), "points": 2,
                       "max_joint_change_rad": round(change, 6), "final_joints": target}
        if self.fail_next is not None:
            reason, self.fail_next = self.fail_next, None
            self._add(rec, None)
            self._finish(rec, "ABORTED", reason)
        elif plan_only or (cmd == "move_relative" and tool == self._tool):
            self._add(rec, None)
            self._finish(rec, "SUCCEEDED")
        else:
            rec["executed"] = True
            self._add(rec, {"motion_id": mid, "resource": "arm", "t": 0.0, "dur": duration,
                            "from": list(self.joints), "to": target,
                            "tool_from": list(self._tool), "tool_to": tool})
        return None

    def _gripper_motion(self, r: dict[str, Any], mid: str) -> str | None:
        if not self.gripper:
            return "no_end_effector"
        target = {"gripper_open": 1.0, "gripper_close": 0.0}.get(r["cmd"])
        if target is None:
            target = float(r["position"])
        effort = r.get("effort")
        if not 0.0 <= target <= 1.0 or (effort is not None and not 0.0 <= effort <= 1.0):
            return "bad_params"
        rec = self._new_record(mid, r["cmd"], "gripper")
        rec["executed"] = True
        if self.gripper_blocks:  # stops short of the target, holding
            target = target + (self._grip - target) * 0.3
        self._add(rec, {"motion_id": mid, "resource": "gripper", "t": 0.0, "dur": TOOL_MOVE_S,
                        "from": self._grip, "to": target})
        return None

    def _finish(self, rec: dict[str, Any], state: str, reason: str = "") -> None:
        if rec["state"] != "ACTIVE":
            return
        rec.update(state=state, reason=reason, phase="done")
        self._runs.pop(rec["resource"], None)
        if state == "SUCCEEDED" and rec["resource"] == "gripper":
            rec["result"] = "blocked" if self.gripper_blocks else "reached"

    def _end_all(self, state: str, reason: str) -> None:
        for run in list(self._runs.values()):
            self._finish(self._records[run["motion_id"]], state, reason)

    def _estop(self, reason: str) -> None:
        self.latched, self._latch_reason = True, reason
        self._end_all("CANCELED", "estop")

    # ---- what a person at the robot does (the operator port) ----

    def operator(self, cmd: str) -> None:
        """``estop`` or ``release``, as from the robot's own operator tools."""
        with self._lock:
            if cmd == "estop":
                self._estop("operator")
            elif cmd == "release":
                self.latched, self._latch_reason = False, None

    def restart(self) -> None:
        """The app restarted: a new instance_id, the motion history gone, the arm where it was."""
        with self._lock:
            joints, tool, grip = self.joints, self._tool, self._grip
            self._reset()
            self.joints, self._tool, self._grip = joints, tool, grip

    # ---- the robot ----

    def step(self, dt: float) -> None:
        """Advance the active motions ``dt`` seconds."""
        with self._lock:
            if self.latched:
                return
            for run in list(self._runs.values()):
                run["t"] += max(0.0, dt)
                f = 1.0 if run["dur"] <= 0 else min(1.0, run["t"] / run["dur"])
                if run["resource"] == "gripper":
                    self._grip = run["to"] if f >= 1.0 else run["from"] + (run["to"] - run["from"]) * f
                elif f >= 1.0:
                    self.joints, self._tool = list(run["to"]), list(run["tool_to"])
                else:
                    self.joints = [a + (b - a) * f for a, b in zip(run["from"], run["to"])]
                    self._tool = [a + (b - a) * f for a, b in zip(run["tool_from"], run["tool_to"])]
                if f >= 1.0:
                    self._finish(self._records[run["motion_id"]], "SUCCEEDED")

    # ---- capabilities and status ----

    def _capabilities(self) -> dict[str, Any]:
        joints = [{"name": n, "lower": -LIMIT_RAD, "upper": LIMIT_RAD, "velocity": 2.0}
                  for n in JOINT_NAMES]
        ee = {"kind": "gripper"} if self.gripper else None
        limits = {"max_relative_step_m": MAX_STEP_M, "workspace": None, "motion_timeout_s": 30.0}
        digest = hashlib.sha256(json.dumps(
            {"description": {"robot": self.robot, "chains": [{
                "name": "main", "base_frame": "base", "tool_xyz": [0.0, 0.0, 0.08], "joints": joints,
                "named_poses": POSES}]},
             "config": {"end_effector": ee, "limits": limits, "tolerances": _TOLERANCES}},
            sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()).hexdigest()
        return {
            "api": "arm_api", "version": self.version, "robot": self.robot,
            "instance_id": self.instance_id, "description_sha256": digest,
            "resources": ["arm", "gripper"] if self.gripper else ["arm"],
            "chains": [{"name": "main", "commandable": True, "joints": joints,
                        "named_poses": list(POSES)}],
            "end_effector": ee,
            "commands": {n: {"ports": list(p), "params": dict(a)} for n, (p, a) in _COMMANDS.items()
                         if self.gripper or n not in _GRIPPER_CMDS},
            "limits": limits, "tolerances": dict(_TOLERANCES),
            "frames": ["base"], "units": {"position": "m", "angle": "rad"},
            "ports": {"operator": self.operator_port,
                      "app": None if self.app_port_off else self.port},
        }

    def _status(self) -> dict[str, Any]:
        fresh = self.gate_fresh
        stale = [] if fresh else ["gate"] + (["gripper"] if self.gripper else [])
        grip = None
        if self.gripper:
            grip = {"kind": "gripper", "position": self._grip, "target": self._grip,
                    "id": f"fake-ee-{self._seq}", "state": "reached", "fault": None,
                    "age_s": 0.0 if fresh else None}

        def latest(res: str) -> dict[str, Any] | None:
            mid = self._latest.get(res)
            return self._public(self._records[mid]) if mid in self._records else None

        return {
            "robot": self.robot, "instance_id": self.instance_id, "time": round(time.time(), 3),
            "stale": stale,
            "joints": {"names": list(JOINT_NAMES), "positions": list(self.joints), "age_s": 0.0},
            "tool_pose": {"position": list(self._tool), "orientation": [0.0, 0.0, 0.0, 1.0],
                          "frame": "base", "age_s": 0.0},
            "gripper": grip,
            "gate": {"latched": self.latched if fresh else None,
                     "latch_reason": self._latch_reason, "age_s": 0.0 if fresh else None,
                     "stop": {"id": f"fake-stop-{self._stops}", "state": "confirmed"}
                     if self._stops else None, "estop_state": None},
            "motion": latest("arm"), "gripper_motion": latest("gripper"),
        }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0] if __doc__ else None)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=19989, help="the application port")
    ap.add_argument("--operator-port", type=int, default=19988, help="reported in capabilities")
    ap.add_argument("--robot", default="fake_arm")
    ap.add_argument("--no-gripper", action="store_true")
    ap.add_argument("--speed", type=float, default=2.0, help="rad/s")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO)
    fake = FakeArmApi(a.host, a.port, robot=a.robot, gripper=not a.no_gripper,
                      operator_port=a.operator_port, speed_rad_s=a.speed).start()
    logger.info("fake arm_api %s on %s", a.robot, fake.addr)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        fake.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
