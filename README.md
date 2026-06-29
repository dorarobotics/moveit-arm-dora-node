# moveit-arm-dora-node

MoveIt-based arm vendor adapter conforming to `SPEC-VENDOR-NODE-V1`. Wraps
[dora-moveit2](https://github.com/bobdingAI/dora-moveit2) and exposes ~12 verbs
covering motion, planning, gripper, and scene management.

## Quick start

```bash
# To actually drive an arm you need the runtime planning backend (dora-moveit2):
pip install -e ".[runtime]"
dora up
dora start examples/dataflow-standalone.yml
```

The base `pip install -e .` is enough for unit tests and Mode C type imports
(both use the in-process fakes); the `runtime` extra pulls in `dora-moveit2`,
the planning/IK/execution backend required for real motion.

See `examples/` for Mode B (pure dora) and Mode C (client library, no dora).

## Run modes

| Mode | What it is | Octos? | Entry point |
|---|---|---|---|
| **MuJoCo sim, no Octos** | full dora pipeline driving MuJoCo, scripted by a pure-dora driver | no | [`RUN_MUJOCO_STANDALONE.md`](RUN_MUJOCO_STANDALONE.md) + `examples/run-mujoco-standalone.sh` |
| **MuJoCo sim, with Octos** | LLM agent → bridge → this node | yes | `skill_pack/dataflows/ur5e-mujoco-bridge.yaml` |
| **Mode B (pure dora, no sim)** | heartbeat driver + printer, no planning backend | no | `examples/dataflow-standalone.yml` |
| **Mode C (client library)** | drive the arm in-process, no dora | no | `examples/client_only.py` |

To run the node against MuJoCo **without Octos**, start with
[`RUN_MUJOCO_STANDALONE.md`](RUN_MUJOCO_STANDALONE.md) (turnkey:
`DORA_MOVEIT2=… bash examples/run-mujoco-standalone.sh`). Only one node in the
working Octos demo (`octos_spec_bridge`) is Octos-specific; the standalone
dataflow replaces it with `examples/mujoco_arm_driver.py` and changes nothing
else.

## License

Apache-2.0 — see LICENSE.
