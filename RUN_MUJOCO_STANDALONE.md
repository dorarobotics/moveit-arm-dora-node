# Running `moveit-arm-dora-node` with MuJoCo — without Octos

This guide runs the arm vendor node against the **MuJoCo simulation** with **no
Octos** in the loop (no SKILL.md, no LLM agent, no octos core). The working
Octos demo (`skill_pack/dataflows/ur5e-mujoco-bridge.yaml`) is reused almost
verbatim — the key fact is that **only one node in it is Octos-specific**.

## TL;DR

```bash
DORA_MOVEIT2=/path/to/dora-moveit2 bash examples/run-mujoco-standalone.sh
```

That resolves paths, brings dora up, and runs a scripted arm sequence in MuJoCo
(headless). Read on for what it does and the manual equivalent.

## What is and isn't Octos

The Octos MuJoCo dataflow is an 8-node pipeline:

```
octos agent ──HTTP :8768──► bridge ──cmd_request──► moveit_arm ──┬─ plan_request ─► planner
 (SKILL.md, LLM)          (octos_spec_bridge)     (this repo)    ├─ ik_request   ─► ik_solver
                                                                  ├─ scene_command─► planning_scene
                                                                  ├─ cartesian_traj─► trajectory_executor
                                                                  └─ gripper_command─► gripper_merge
   trajectory_executor ─joint_commands─► gripper_merge ─control_input─► mujoco_sim
   mujoco_sim ─joint_positions─► (planner / ik / executor / planning_scene / moveit_arm)
```

Only **`bridge`** (the `octos_spec_bridge` HTTP server) and the **octos agent**
above it belong to Octos. `moveit_arm`, `planner`, `ik_solver`,
`trajectory_executor`, `planning_scene`, `gripper_merge`, and `mujoco_sim` are
all generic dora — none of them import or know about Octos.

So there are two ways to run without Octos:

| | Approach A — pure dora | Approach B — drive the bridge HTTP yourself |
|---|---|---|
| What you remove | the `bridge` node **and** the octos agent | only the octos **agent** (SKILL.md/LLM) |
| What drives the arm | `examples/mujoco_arm_driver.py` (scripted cmd_request) | `curl`/Python POST to `http://127.0.0.1:8768/tools/<verb>` |
| Octos code in process | none at all | `octos_spec_bridge` (HTTP translator only) |
| Best for | a clean, self-contained sim demo | reusing the exact proven dataflow / ad-hoc commands |

Approach A is the "cleanest non-Octos" path and is the one committed here
(`examples/dataflow-mujoco-standalone.yml` + `examples/mujoco_arm_driver.py`,
launched by `examples/run-mujoco-standalone.sh`).

---

## Prerequisites

1. **dora-moveit2 checkout** (the planning/IK/execution + MuJoCo backend):
   <https://github.com/bobdingAI/dora-moveit2>

2. **A Python venv** with everything installed:

   ```bash
   # from the dora-moveit2 checkout
   pip install -e dora_moveit/            # MoveGroup + planner/ik/executor
   pip install -e dora-mujoco/            # the MuJoCo dora node
   pip install -e examples/move_group_demo/   # ur5e config + node scripts + models

   # from this repo (moveit-arm-dora-node)
   pip install -e ".[runtime]"            # the SPEC node + dora-moveit backend
   ```

3. **Matched dora 0.2.x.** The dora **CLI** and the Python **`dora-rs`** package
   must both be 0.2.x (this node pins `dora-rs>=0.2.1,<0.3`). Verify:

   ```bash
   dora --version            # 0.2.x
   python -c "import dora; print(dora.__version__)"   # 0.2.x
   ```

> **Headless / IK notes.** `MUJOCO_HEADLESS=1` needs no display. `IK_SOLVER_TYPE=de`
> selects the pure-numpy solver so `tracikpy` is not required. Both are already
> set in the dataflow.

---

## Approach A — pure dora (recommended)

### Turnkey

```bash
DORA_MOVEIT2=/path/to/dora-moveit2 bash examples/run-mujoco-standalone.sh
# HEADLESS=0 ... to open the MuJoCo viewer
```

`examples/run-mujoco-standalone.sh` autodetects `DORA_MOVEIT2` from a few common
locations (override via env), writes a `venv-python` launcher into the run dir,
resolves the dataflow's `${VARS}`, cleans up any stale dora daemon, brings dora
up, and starts the dataflow attached. Ctrl-C tears everything down.

What happens: `moveit_arm` publishes its `capabilities` advert on startup; the
`arm_driver` node sees it and fires the scripted sequence, advancing on each
`cmd_response`:

```
move_to_named "home" → move_to_pose [0.4,0,0.3] → gripper.close → gripper.open → move_to_named "home"
```

Output looks like:

```
[driver] -> step 0/4 vendor.moveit.arm.move_to_named {'name': 'home'} (request_id=...)
[driver] <- step 0 ok=True code=0
...
[driver] sequence complete.
[state] {"seq": .., "joint_positions": [...], "gripper_width": .., "estopped": false}
```

**Edit the motion** by changing `_build_sequence()` in
`examples/mujoco_arm_driver.py`. Each step blocks on the previous step's
`cmd_response`, so motion verbs (which return `DEFERRED` and resolve only when the
MuJoCo move finishes) sequence correctly with no sleeps.

### Manual (what the launcher automates)

dora does **not** expand `${VARS}` inside `path:` / `args:`, so the committed
`examples/dataflow-mujoco-standalone.yml` is a **wiring reference**. Resolve it to
real paths in the dora-moveit2 example dir and run from there:

```bash
export DORA_MOVEIT2=/abs/path/to/dora-moveit2
export SKILL_PACK=/abs/path/to/moveit-arm-dora-node/skill_pack
export MOVEIT_ARM_REPO=/abs/path/to/moveit-arm-dora-node

RUN_DIR="$DORA_MOVEIT2/examples/move_group_demo"
sed -e "s#\${DORA_MOVEIT2}#$DORA_MOVEIT2#g" \
    -e "s#\${SKILL_PACK}#$SKILL_PACK#g" \
    -e "s#\${MOVEIT_ARM_REPO}#$MOVEIT_ARM_REPO#g" \
    "$MOVEIT_ARM_REPO/examples/dataflow-mujoco-standalone.yml" \
    > "$RUN_DIR/dataflow-mujoco-standalone.resolved.yml"

printf '#!/usr/bin/env bash\nexec '"$(command -v python)"' "$@"\n' > "$RUN_DIR/venv-python"
chmod +x "$RUN_DIR/venv-python"

cd "$RUN_DIR"
dora up
dora start dataflow-mujoco-standalone.resolved.yml --attach
```

### Want a viewer instead of headless?

Pass `HEADLESS=0` to the launcher, or point `mujoco_sim` at
`dora-mujoco/dora_mujoco/main_viewer.sh` and drop `MUJOCO_HEADLESS` (needs a
display / `MUJOCO_GL=glfw`), matching upstream
`examples/move_group_demo/dataflows/ur5e_example_mujoco.yml`.

---

## Approach B — keep the bridge, drive it over HTTP (no octos agent)

If you prefer to reuse the exact Octos dataflow unchanged, just don't launch the
octos agent — the `bridge` is only an HTTP→dora translator. Start the Octos
dataflow as usual, then POST SPEC verbs to the bridge yourself:

```bash
BASE=http://127.0.0.1:8768   # bridge tool route is /tools/<verb>

curl -s -X POST "$BASE/tools/vendor.moveit.arm.move_to_named" \
     -H 'content-type: application/json' -d '{"name":"home"}'

curl -s -X POST "$BASE/tools/vendor.moveit.arm.move_to_pose" \
     -H 'content-type: application/json' \
     -d '{"pose":{"position":[0.4,0.0,0.3],"orientation":[0.0,0.0,0.0,1.0]}}'

curl -s -X POST "$BASE/tools/vendor.moveit.arm.gripper.close" -d '{}'
curl -s -X POST "$BASE/tools/vendor.moveit.arm.gripper.open"  -d '{}'
```

This is what the Octos skills do internally (`skill_pack/arm_skills.py` posts to
`${ARM_BRIDGE_URL}/tools/<verb>`); you're just doing it without the LLM agent.

---

## Verb reference (SPEC-VENDOR-NODE-V1)

The node registers these verbs (see `moveit_arm_node/node.py`). On the
auto-executing sim dataflow, `plan` / `execute` are intentionally rejected — use
the `move_*` verbs, which plan **and** execute in one call.

| Verb | Params | Notes |
|---|---|---|
| `robot.heartbeat` | — | deadman; disabled in sim (`HEARTBEAT_TIMEOUT_MS=0`) |
| `robot.estop` | `reason?` | latches; blocks further motion |
| `robot.release_control` | `control_source?` | |
| `robot.get_capabilities` | — | also emitted on the `capabilities` stream at startup |
| `vendor.moveit.arm.move_to_named` | `name` | e.g. `"home"`; **deferred** until motion completes |
| `vendor.moveit.arm.move_to_pose` | `pose={position:[x,y,z], orientation:[x,y,z,w]}` | **deferred** |
| `vendor.moveit.arm.move_to_joint_state` | `joints:[…]` (len = arm DOF) | **deferred** |
| `vendor.moveit.arm.gripper.set` | `width` (≥0, metres) | |
| `vendor.moveit.arm.gripper.open` / `.close` | — | |
| `vendor.moveit.arm.scene.add_collision` | `object={…}` | |
| `vendor.moveit.arm.scene.clear` | — | |

**Response codes:** `0` success · `INVALID_PARAMS` · `CONTROLLER_BUSY` (a motion
already in flight) · `VENDOR_ERROR` (incl. estop) · `BRIDGE_TIMEOUT` (motion
exceeded `MOTION_DEADLINE_S`=55 s).

---

## reBot or other arms

Swap four things, exactly as the Octos reBot dataflow does
(`skill_pack/dataflows/rebot-mujoco-bridge.yaml`):

1. `MODEL_NAME` → `models/rebot_pickplace.xml`
2. `ROBOT_CONFIG_MODULE` → `move_group_demo.config.rebot`
3. `gripper_merge` env → invert `GRIPPER_CTRL_MIN/MAX` (reBot: low ctrl = closed)
4. `ROBOT_ID` → `rebot-001` (set on both `moveit_arm` and `arm_driver`)

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Nodes start then exit immediately | dora CLI / `dora-rs` minor-version mismatch — pin both to 0.2.x |
| `arm_driver` never sends step 0 | it waits for the `capabilities` advert; check `moveit_arm` actually started (look for its log) |
| Motion `cmd_response` never arrives | the `joint_positions` 10 Hz stream drives deferred-op resolution — if `mujoco_sim` died, the move can't resolve (backstops at `BRIDGE_TIMEOUT` 55 s) |
| Two MuJoCo windows | a second `dora up` spawned a second daemon — the launcher polls instead; if running manually, `dora destroy` then a single `dora up` |
| `unknown variant 'socket_addr'` / "message format not compatible" | dora version mismatch (same as above) |
| `tracikpy` import error | ensure `IK_SOLVER_TYPE=de` (pure-numpy) is set on `ik_solver` |
| Gripper closes when it should open | `gripper_merge` ctrl mapping is robot-specific — check `GRIPPER_CTRL_MIN/MAX` vs the model's actuator |
