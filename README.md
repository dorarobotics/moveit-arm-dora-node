# moveit-arm-dora-node

Robot-arm adapter conforming to `SPEC-VENDOR-NODE-V1`. It lets octos drive an arm that runs
[dora-moveit](https://github.com/dora-rs/dora-moveit): octos calls SPEC verbs, and moveit-arm turns
them into requests on dora-moveit's **arm command interface, arm_api 1.0**.

Requires dora-moveit `20c51e6` or later (arm_api `>=1.0,<2`).

## Architecture

```
octos ──HTTP── octos-dora-bridge ──dora── moveit_arm            octos' dataflow, its own dora version
                                              │
                                              │  JSON over loopback UDP (arm_api 1.0, application port)
                                              ▼
                                   dora-moveit: arm_command     the arm's dataflow, its own dora version
                                              │
                     MoveGroup (IK, planner) → safety gate → arm adapter (arm + gripper) → arm
```

moveit-arm and dora-moveit share no dataflow and no dora topics. dora-moveit's `arm_command` app serves
arm_api on two loopback UDP ports of the robot's computer: the **application port**, for programs such as
this node, and the **operator port**, for the people at the robot. moveit-arm is a client of the
application port only, the way a MoveIt application is a client of MoveGroup's interfaces. Each side keeps
its own dora version. The contract is dora-moveit's `docs/ARM_API.md`; the node carries its own
standard-library client of it (`moveit_arm_node.arm_api`) and needs no dora-moveit install.

dora-moveit plans and checks every motion, owns the safety gate, and drives the gripper through the arm's
adapter. The node adds what a SPEC caller needs on top: the verbs, a controller slot per `control_source`,
a deadman on `robot.heartbeat`, and the `state` and `safety_event` streams.

## Verbs

| Verb | arm_api | Reply |
|---|---|---|
| `vendor.dora_moveit.arm.motion.move_to_named` `{"name": "home"}` | `move_named` | when the motion has ended; `state.describe` lists the named poses |
| `vendor.dora_moveit.arm.motion.move_to_joint_state` `{"joints": [rad, ...]}` or `{"joints": {"<joint>": rad}}` | `move_joints` | when the motion has ended; `state.describe` lists the joints in order |
| `vendor.dora_moveit.arm.motion.move_to_pose` `{"pose": {"position": [x, y, z], "orientation": [x, y, z, w]}}` | `move_pose` | when the motion has ended; metres, base frame; `orientation` is optional, and `position` / `orientation` may also be given without `pose` |
| `vendor.dora_moveit.arm.motion.move_relative` `{"dx": m, "dy": m, "dz": m}` or `{"direction": "up", "distance": m}` | `move_relative` | when the motion has ended; a tool move in the base frame: `left` +y, `right` −y, `up` +z, `down` −z, `forward` +x, `back` −x |
| `vendor.dora_moveit.arm.motion.stop` | `stop` | at once; holds the arm and the gripper; never refused by the node (works while it is estopped, whoever holds the slot) |
| `vendor.dora_moveit.arm.gripper.set` `{"position": 0..1, "effort": 0..1}` | `gripper` | when the motion has ended; 1 is open, 0 closed; `width` is refused (`INVALID_PARAMS`) |
| `vendor.dora_moveit.arm.gripper.open`, `vendor.dora_moveit.arm.gripper.close` `{"effort": 0..1}` | `gripper_open`, `gripper_close` | when the motion has ended |
| `vendor.dora_moveit.arm.state.describe` | `capabilities` | the `arm` declaration: `robot`, `arm_api` version, `instance_id`, `description_sha256`, `chain`, `joints`, `named_poses`, `end_effector`, `limits`, `frames`, `units` |
| `vendor.dora_moveit.arm.state.get` | `status` | the state (see [State stream](#state-stream)), from the latest status poll |
| `robot.estop` `{"reason": "..."}` | `estop` | at once; the node latches, and arm_api latches its gate until a person at the robot releases it |
| `robot.heartbeat` | — | feeds the deadman |
| `robot.release_control` `{"control_source": "..."}` | `stop`, only for the holder's unfinished motion | frees the controller slot; disarms the deadman unless that stop was not taken |
| `robot.get_capabilities` | — (capabilities, cached) | the advert |

Every motion and gripper verb takes `control_source`: one caller holds the controller slot while a motion of
theirs is unfinished, and the node runs one motion per resource (arm, gripper) at a time. The four motion
verbs take `dry_run: true` (arm_api `plan_only`): the arm does not move, and the reply's `data.motion.plan`
has the plan summary (`duration_s`, `points`, `max_joint_change_rad`, `final_joints`).

**A motion or gripper verb replies when its motion has ended**, not when arm_api accepts it:

- `SUCCEEDED`: ok, code `"0"`, `data` = `{"motion": <arm_api motion record>, "joint_positions", "tool_pose"}`.
  A gripper motion's record has `result` `reached`, or `blocked` when the gripper stopped short of its
  target (on an object, for example) and holds there.
- `ABORTED`: `VENDOR_ERROR` "motion aborted: <reason>" (for example `plan_failed`, `workspace`, `timeout`).
- `CANCELED`: `VENDOR_ERROR` "motion canceled: <reason>": `user` after a stop, `estop`, or
  `heartbeat_timeout` when the node's deadman stopped it.
- No end within the reply deadline (`MOTION_REPLY_DEADLINE_S`, by default arm_api's
  `limits.motion_timeout_s` + 5 s, so 35 s): the node sends `stop` and answers `BRIDGE_TIMEOUT`.
- arm_command restarted and does not know the motion: `VENDOR_ERROR` "arm_command restarted: motion ... is lost".

**Refusals come at once.** When arm_api does not take a command, `data` is
`{"arm_api_result", "arm_api_reason"}`:

| arm_api answer | Code |
|---|---|
| `busy` | `CONTROLLER_BUSY` |
| `bad_request`; `refused` with `bad_params`, `unknown_name`, `limits`, `step_too_long`, `multi_chain` or `no_end_effector` | `INVALID_PARAMS` |
| `estop_active`, `gate_unknown`, `not_allowed`, any other `refused`; the node's own `unreachable`, `refused_port`, `unsupported` | `VENDOR_ERROR` |

The node refuses by itself, sending nothing: params it cannot read (`INVALID_PARAMS`), a latched node
(`VENDOR_ERROR` "node is estopped: <reason>"), and a slot held by another `control_source` or an unfinished
motion of the node on the same resource (`CONTROLLER_BUSY`). `params` that is not a JSON object is
`INVALID_PARAMS`, except for `robot.estop` and `motion.stop`, which take it as no params and still act. An
error inside the node answers `VENDOR_ERROR` and the node goes on serving; a motion it was sending is
stopped and its slot freed.

A motion command that gets no reply is sent once more with the same `motion_id`; when that gets none
either, the node sends a `stop` naming it, in case arm_command took it late, and answers `VENDOR_ERROR`
(`unreachable`). When arm_api does not answer the capabilities read that comes before the first command,
the command never goes out: the node answers `VENDOR_ERROR` (`unreachable`) and sends no `stop`.

### Advert and safety tiers

`robot.get_capabilities` and the `capabilities` stream carry the SPEC advert, built from arm_api's
capabilities: every verb whose arm_api command the application port takes (the gripper verbs only on an arm
with a gripper), each with its `safety_tier`, plus `safety.heartbeat_timeout_ms` and the `arm` declaration.
Until the capabilities have been read, only `robot.heartbeat`, `robot.release_control`,
`robot.get_capabilities`, `robot.estop` and `vendor.dora_moveit.arm.motion.stop` are advertised. The node
publishes the advert again whenever it changes (capabilities read, arm_command restarted).

| Verbs | `safety_tier` |
|---|---|
| `vendor.dora_moveit.arm.state.*`, `robot.heartbeat`, `robot.get_capabilities`, `robot.release_control` | `observe` |
| `vendor.dora_moveit.arm.motion.*`, `vendor.dora_moveit.arm.gripper.*` | `safe_motion` |
| `robot.estop` | `emergency_override` |

### Through the octos bridge

- **Set the bridge's `CMD_TIMEOUT_S` above the reply deadline, with room for the round trips.** Motion
  verbs reply when the motion ends: up to the reply deadline (`MOTION_REPLY_DEADLINE_S`, by default arm_api's
  motion timeout + 5 s, so 35 s), plus the round trips before and after it (the move and its resend, and at
  the deadline a `stop` and its resend: up to four `DORA_MOVEIT_ARM_API_TIMEOUT_S`). 40 covers only the
  defaults (a 30 s motion timeout + 5 s, 1 s reply timeouts). When you raise `MOTION_REPLY_DEADLINE_S`, the
  arm's motion timeout (dora-moveit's `ARM_COMMAND_MOTION_TIMEOUT_S`) or `DORA_MOVEIT_ARM_API_TIMEOUT_S`,
  raise `CMD_TIMEOUT_S` too: at least the reply deadline + 4 × the reply timeout + 1 s. A shorter bridge
  timeout gives up before the reply comes.
- A bridge with `MAX_ALLOWED_TIER=safe_motion` (a common default) passes the `observe` and `safe_motion`
  verbs, and always passes `emergency_override` verbs such as `robot.estop`. A verb without a tier would be
  filtered out; every verb here has one.
- The bridge sends `robot.heartbeat` at half of the advert's `safety.heartbeat_timeout_ms`.

## Not in arm_api 1.0, so gone since 0.2.0

0.1.0 ran a MoveGroup planner inside this node, on shared dora topics, with its own gripper drivers.
dora-moveit owns planning and the gripper now, and arm_api 1.0 cannot express everything 0.1.0 offered:

- **Planning without moving** (`plan`): pass `dry_run: true` to a motion verb instead. The reply carries a
  plan summary, not a trajectory.
- **Executing a trajectory** (`execute`): arm_api 1.0 cannot run a trajectory. A later arm_api minor
  version may add running a stored `dry_run` plan. A caller's own trajectory will not be taken: dora-moveit
  plans and checks every motion itself.
- **Collision objects** (`scene.add_collision`, `scene.clear`): arm_api 1.0 has no planning-scene
  commands. Adding and removing boxes, spheres and cylinders is a possible addition to a later minor version.
- **Gripper width in metres** (`gripper.set {"width"}`, the state's `gripper_width`): the gripper takes a
  position from 0 (closed) to 1 (open). A later minor version may report the stroke in metres; `width` can
  then come back.
- **The blocking Python client** that moved the arm (`MoveItArmClient`): `moveit_arm_node.client` keeps
  typed config and state. To command the arm from Python, use `moveit_arm_node.arm_api.ArmApiClient`
  (see [Python without dora](#python-without-dora-mode-c)).
- **The skill pack** (pick-and-place skills, the LLM agent, their dataflows and scripts): see the `v0.1.0`
  tag.
- **0.1.0's verb names** (vendor `moveit`, four parts, such as `...arm.move_to_named`): no aliases. Verbs
  are now `vendor.dora_moveit.arm.<group>.<name>` plus `robot.*`.
- **`GRIPPER_DRIVER`, `ROBOT_CONFIG_MODULE`** and the MoveGroup inputs and outputs of `plugin.yaml`: the
  arm's package describes the arm, and its adapter behind arm_command drives the gripper.

## State stream

`state` at 5 Hz, from arm_api's `status`, polled at 5 Hz:

- `seq`, `robot_id`;
- `joint_names`, `joint_positions` (rad);
- `tool_pose` `{"position", "orientation" (x, y, z, w), "frame"}`;
- `gripper` `{"position" (0..1, 1 open), "state", "fault"}`, null on an arm without one;
- `motion`, `gripper_motion`: the latest arm and gripper motion, `{"motion_id", "cmd", "state", "phase",
  "reason"}`, with `state` `ACTIVE`, `SUCCEEDED`, `ABORTED` or `CANCELED`;
- `estopped` / `estop_reason`: the node's latch (`robot.estop`'s reason, or `heartbeat_timeout`), else a
  latch at the robot, shown as `arm_api:<latch_reason>`;
- `controller_holder`;
- `arm_api` `{"connected", "error", "robot", "instance_id", "latched", "latch_reason", "stop",
  "estop_state", "stale"}`.

When arm_api is not connected (no reply, a status older than 2 s, or a failed port check), the arm's parts
are null and `arm_api` is `{"connected": false, "error": <why>}`.

`safety_event`, each with a `seq`:

- `{"kind": "estop", "robot_id", "reason"}` on `robot.estop`;
- `{"kind": "heartbeat_timeout", "robot_id", "stop": <arm_api result of the stop>}` when the deadman fires;
- `{"kind": "estop", "source": "arm_api", "robot_id", "reason": "arm_api:<latch_reason>"}`, once per latch
  at the robot (a person at the robot, the arm's own controller), while the node itself is not latched.

## Configuration (env)

| Variable | Default | |
|---|---|---|
| `ROBOT_ID` | required | the SPEC target id |
| `DORA_MOVEIT_ARM_API` | `127.0.0.1:9989` | arm_command's application port; IPv4 loopback hosts only, `127.x.x.x` or `localhost` (the node runs on the robot's computer) |
| `DORA_MOVEIT_ARM_API_TIMEOUT_S` | `1.0` | reply timeout per request, in seconds: more than 0, at most 10 |
| `ARM_API_OPERATOR_PORT` | `9988` | arm_api's operator port, 1..65535: the node refuses to start when `DORA_MOVEIT_ARM_API` names it |
| `HEARTBEAT_TIMEOUT_MS` | `1000` | the deadman, an integer number of milliseconds >= 0; `0` disables it (simulation only; the node logs a warning) |
| `MOTION_REPLY_DEADLINE_S` | arm_api's `limits.motion_timeout_s` + 5 | how long a motion verb's reply may wait before the node sends `stop` and answers `BRIDGE_TIMEOUT` |
| `LOG_LEVEL` | `INFO` | |

`plugin.yaml`'s `heartbeat_timeout_ms` and `dora_moveit_arm_api` are the same settings.

**The settings and the port are checked.** At start, the node refuses (exits with a message naming the
setting) a host that is not IPv4 loopback, the operator port, and an `ARM_API_OPERATOR_PORT`,
`DORA_MOVEIT_ARM_API_TIMEOUT_S` or `HEARTBEAT_TIMEOUT_MS` out of its range. Once it reads the capabilities,
it also refuses a server that is not arm_api 1.x (`unsupported`), and a port that is not the application
port of a standalone arm_api: the operator port, a port other than `ports.app`, or no application port at
all, as in managed mode (`refused_port`). The node then goes silent
until it restarts: it sends nothing more, not even `stop` or `estop`, every command answers `VENDOR_ERROR`
with that `arm_api_result`, and `state.arm_api.error` says why.

## Deadman, stop, estop and release

- **Deadman.** While a motion of the node is unfinished (arm or gripper), the node watches
  `robot.heartbeat`. When the heartbeats lapse for `HEARTBEAT_TIMEOUT_MS`, the node latches
  (`heartbeat_timeout`), sends arm_api `stop` without a `motion_id` (it holds the arm and the gripper; sent
  once more when there is no reply), answers the unfinished motions "motion canceled: heartbeat_timeout",
  and emits a `heartbeat_timeout` safety event. It is a stop, not an e-stop. dora-moveit has no deadman of
  its own: a client that wraps callers who can go away watches them.
- **`motion.stop`** sends `stop` whatever the node's latch and whoever holds the slot. The motions it ends
  answer "motion canceled: user".
- **`robot.estop`** latches the node, emits an `estop` safety event and sends arm_api `estop` (the reason cut
  to 64 characters; sent once more when there is no reply). It is never refused for its params. When
  arm_api does not confirm, the reply is `VENDOR_ERROR` with `data.arm_api_result`, and the node stays
  latched. arm_api's `estop` is a software stop through dora-moveit's safety gate and the arm's adapter: it
  is not the machine's hardware emergency stop and does not replace it.
- **The node's own latch** (`robot.estop`, `heartbeat_timeout`) lasts until the node restarts. Motion and
  gripper verbs are refused; `motion.stop`, `robot.estop` and the `observe` verbs still work.
- **The node never sends `release`** and never uses the operator port: its client has no release method and
  refuses to send one. A latch at the robot is released by a person there, through the operator port
  (`dora-moveit-arm --operator release`); with an external gate, the arm's own controller releases it. The
  arm does not resume an earlier motion.
- **When the node stops** (dora's `STOP`, Ctrl-C, or an error that ends its loop), it sends a `stop`
  naming each of its unfinished motions, so that none runs on unwatched, and answers the motion verbs still
  waiting `VENDOR_ERROR` "node stopping" while dora still takes its outputs. If the process is killed
  outright, nothing is sent: the motion runs to its end or to arm_api's motion timeout.
- **`robot.release_control`** by the holder first sends a `stop` naming the holder's unfinished motion, if
  there is one, so that no motion runs on unwatched; then it frees the slot. It disarms the deadman only when
  that stop was taken (`ok`) or the motion had already ended (`not_active`), or when there was nothing to
  stop. When arm_api does not take the stop (no reply, a refusal), the deadman stays armed while the motion
  is unfinished: without heartbeats it fires, latches the node and sends its own `stop`. A call by anyone
  else changes nothing.

Limits:

- Through octos, the bridge sends the heartbeats on its own, so the deadman catches a dead bridge, not a lost
  agent. A lost agent is bounded by dora-moveit: a relative move by `max_relative_step_m` (0.10 m), every
  motion by the motion timeout (30 s).
- A verb's round trips to arm_api run on the dora event thread, up to `DORA_MOVEIT_ARM_API_TIMEOUT_S` each.
  A motion verb can hold the thread for up to four of them when none is answered (the move, its resend, a
  `stop` naming it and that stop's resend), or three (the move, its resend and a lookup of the motion);
  `robot.estop`, `motion.stop` and `robot.release_control` for two (the command and its resend). With the
  default 1 s timeout that is up to 4 s, with the largest allowed (10 s) up to 40 s. Heartbeats queue behind
  them, so a stalled arm_command can make the deadman stop the arm. That is the safe direction.

## Quick start (no robot)

```bash
pip install -e .
DORA_ALLOW_SHELL_NODES=true dora up
dora start examples/dataflow-standalone.yml
```

The example's nodes are shell nodes, which the dora daemon runs only when it was started with
`DORA_ALLOW_SHELL_NODES=true`.

`examples/fake_arm_api.py` stands in for arm_command: a toy arm_api 1.0 server with a four-joint arm and a
gripper (`moveit_arm_node/fake_arm_api.py`, also used by the tests; `python -m moveit_arm_node.fake_arm_api
--port 19989` runs it alone). The example does not use arm_api's default ports: it uses 19988 (operator)
and 19989 (application). `fake_arm_api` binds 19989 before it joins the dataflow; when something else
already holds that port, it exits with an error and the dataflow does not start.

`cmd_driver.py` sends a heartbeat every second and plays a short octos script (capabilities, state, home,
up 3 cm, close the gripper, stop, estop, then a motion that the latched node refuses), and `printer.py`
prints what moveit-arm answers and streams.

## Simulation

dora-moveit's reference arm in MuJoCo, with arm_command on the example's ports:

```bash
dora-moveit-render --package builtin:ref_arm --package builtin:arm_command --workspace build/ws \
    --adapter ref_sim --app arm_command \
    --set ARM_API_OPERATOR_PORT=19988 --set ARM_API_APP_PORT=19989
dora run build/ws/flows/ref_sim/ref_sim.gen.yml
```

Then start the example dataflow with its `fake_arm_api` node removed: `moveit_arm` already points at
`127.0.0.1:19989`. The node must go: arm_command now holds 19989, so `fake_arm_api` would fail to bind it.

`ref_sim` has no gripper, so the gripper verbs are not advertised and arm_api refuses them
(`no_end_effector`, so `INVALID_PARAMS`). `--adapter ref_fake` (no physics, with a gripper) covers them.

## Real arm

Run arm_command in the arm's own dataflow: render the arm's package with `--package builtin:arm_command
--app arm_command`. Run moveit-arm on the same computer, with `DORA_MOVEIT_ARM_API` pointing at
arm_command's application port. Set the octos bridge's `CMD_TIMEOUT_S` above the reply deadline (40 or
more with the defaults; see [Through the octos bridge](#through-the-octos-bridge)), and keep
`HEARTBEAT_TIMEOUT_MS` above 0. Powered steps (power, enabling the arm, releasing an e-stop) follow the arm
package's own README.

## Python without dora (Mode C)

`moveit_arm_node.arm_api.ArmApiClient` is a standard-library client of the application port: `capabilities`,
`status`, `motion`, the `move_*` and `gripper*` commands, `stop` and `estop` (no `release`).
`moveit_arm_node.client` has `ArmConfig(robot_id, arm_api)` and `client.state.RobotState.from_snapshot()`,
a typed view of the `state` stream. `examples/client_only.py` runs both against the toy server on a free
port.

## Tests

```bash
pip install -e ".[dev]"
pytest -q && ruff check moveit_arm_node tests && mypy moveit_arm_node
```

The tests need neither dora nor dora-moveit. The node's logic runs against a scripted bridge
(`tests/fakes.py`); the client, bridge and runtime run end to end against the toy server on a free loopback
port.

### Cross-check against the core

`tests/test_core_contract.py` runs the node's bridge and runtime against dora-moveit's real arm_api server
(`ArmCommandState`, served by the core's own `drain` and `step`) and compares the toy server's shapes with it. It is
skipped unless dora-moveit is importable, so the normal run and CI skip it. Run it with an interpreter that has
dora-moveit (a dora-moveit checkout's venv works; install nothing into it):

```bash
PYTHONPATH=. <dora-moveit venv>/bin/python -m pytest tests/test_core_contract.py -v
```

### Smoke test against ref_sim

`tests/test_sim_smoke.py` drives the runtime against a running dora-moveit dataflow. It is skipped unless
`MOVEIT_ARM_SMOKE_API` is set. It starts nothing: render and start the flow yourself, on ports that do not clash with a
real arm's:

```bash
dora-moveit-render --package builtin:ref_arm --package builtin:arm_command --workspace <workspace> \
  --adapter ref_sim --app arm_command --name thin_smoke_ref_sim \
  --set ARM_API_OPERATOR_PORT=19988 --set ARM_API_APP_PORT=19989
# start <workspace>/flows/thin_smoke_ref_sim/thin_smoke_ref_sim.gen.yml with dora, then:
MOVEIT_ARM_SMOKE_API=127.0.0.1:19989 MOVEIT_ARM_SMOKE_OPERATOR=19988 pytest tests/test_sim_smoke.py -v
```

`MOVEIT_ARM_SMOKE_OPERATOR` lets the test play the person at the robot: it sends a raw `release` datagram to the
operator port to clear an e-stop (the node never does). Without it, that one test is skipped.

The test moves an arm and releases its e-stop, so it guards what it talks to. When either setting names one of
arm_api's default ports (9988, 9989), where a real arm may answer, the whole module is skipped and says why. Once
connected, it fails before any motion unless the arm is dora-moveit's `ref_arm`. Repeat with
`--adapter ref_fake --name thin_smoke_ref_fake` to run the gripper test, which is skipped on ref_sim. Stop the flow
when done.

## License

Apache-2.0 — see LICENSE.
