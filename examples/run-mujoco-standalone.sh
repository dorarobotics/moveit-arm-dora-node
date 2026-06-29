#!/usr/bin/env bash
# ============================================================================
#  Turnkey launcher — moveit_arm_node + MuJoCo, NO octos.
#
#  Resolves the committed reference dataflow's ${VARS} to real paths, drops a
#  `venv-python` launcher in the run dir, brings dora up cleanly, and starts the
#  scripted arm sequence (examples/mujoco_arm_driver.py drives it; no bridge, no
#  LLM, no octos). See RUN_MUJOCO_STANDALONE.md for the full walkthrough.
#
#  RUN IT:
#      DORA_MOVEIT2=/path/to/dora-moveit2 bash examples/run-mujoco-standalone.sh
#      HEADLESS=0 ... bash examples/run-mujoco-standalone.sh   # MuJoCo viewer
#
#  Env (with detection / fallbacks):
#    DORA_MOVEIT2     dora-moveit2 checkout (autodetected from a few spots)
#    MOVEIT_ARM_REPO  this repo            (default: derived from script path)
#    SKILL_PACK       gripper_merge source (default: $MOVEIT_ARM_REPO/skill_pack)
#    PYTHON           python for nodes     (default: python3)
#    HEADLESS         1 (default) headless, 0 to open the MuJoCo viewer
# ============================================================================
set -uo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
MOVEIT_ARM_REPO="${MOVEIT_ARM_REPO:-$(cd "$SCRIPT_DIR/.." && pwd)}"
SKILL_PACK="${SKILL_PACK:-$MOVEIT_ARM_REPO/skill_pack}"
PYTHON="${PYTHON:-$(command -v python3 || command -v python)}"
HEADLESS="${HEADLESS:-1}"

die() { echo "[mujoco-standalone] ERROR: $*" >&2; exit 1; }

# --- locate dora-moveit2 ---
if [ -z "${DORA_MOVEIT2:-}" ]; then
  for c in \
    "$MOVEIT_ARM_REPO/../dora-moveit2" \
    "/Users/Shared/github_dora_nav_moveit/dora-moveit2" \
    "$HOME/dorarobotics-test/dora-moveit2" \
    "$HOME/Public/github_dora_nav_moveit/dora-moveit2"; do
    [ -d "$c/dora-mujoco" ] && { DORA_MOVEIT2=$(cd "$c" && pwd); break; }
  done
fi
[ -n "${DORA_MOVEIT2:-}" ] && [ -d "$DORA_MOVEIT2/dora-mujoco" ] \
  || die "set DORA_MOVEIT2 to your dora-moveit2 checkout (autodetect failed)"

# --- preflight ---
command -v dora >/dev/null || die "dora CLI not on PATH"
[ -n "$PYTHON" ] && [ -x "$PYTHON" ] || die "python not found (set PYTHON=...)"
MODEL="$DORA_MOVEIT2/examples/move_group_demo/models/ur5e.xml"
[ -f "$MODEL" ] || die "ur5e model missing: $MODEL (pip install -e examples/move_group_demo)"
SRC="$MOVEIT_ARM_REPO/examples/dataflow-mujoco-standalone.yml"
[ -f "$SRC" ] || die "reference dataflow missing: $SRC"

RUN_DIR="$DORA_MOVEIT2/examples/move_group_demo"
YML="$RUN_DIR/dataflow-mujoco-standalone.resolved.yml"

echo "[mujoco-standalone] DORA_MOVEIT2=$DORA_MOVEIT2"
echo "[mujoco-standalone] MOVEIT_ARM_REPO=$MOVEIT_ARM_REPO  (python: $PYTHON)"

# --- venv-python launcher (dora runs each node as ./venv-python <script>) ---
printf '#!/usr/bin/env bash\nexec %q "$@"\n' "$PYTHON" > "$RUN_DIR/venv-python"
chmod +x "$RUN_DIR/venv-python"

# --- resolve ${VARS} -> abs paths; optionally flip to viewer ---
sed -e "s#\${DORA_MOVEIT2}#$DORA_MOVEIT2#g" \
    -e "s#\${SKILL_PACK}#$SKILL_PACK#g" \
    -e "s#\${MOVEIT_ARM_REPO}#$MOVEIT_ARM_REPO#g" \
    "$SRC" > "$YML"
if [ "$HEADLESS" != "1" ]; then
  sed -i.bak -e 's|MUJOCO_HEADLESS: "1"|MUJOCO_HEADLESS: "0"|' "$YML" && rm -f "$YML.bak"
fi

cleanup() {
  echo "[mujoco-standalone] tearing down…"
  dora stop --grace 3 >/dev/null 2>&1 || true
  dora destroy >/dev/null 2>&1 || true
  pkill -9 -f "dora daemon" 2>/dev/null || true       # real names use a SPACE
  pkill -9 -f "dora coordinator" 2>/dev/null || true
  pkill -f dora_mujoco 2>/dev/null || true
}
trap cleanup EXIT

echo "[mujoco-standalone] resetting dora daemon + node orphans…"
pkill -9 -f "dora_mujoco|move_group_demo|moveit_arm_node" 2>/dev/null || true
dora destroy >/dev/null 2>&1 || true
pkill -9 -f "dora daemon" 2>/dev/null || true
pkill -9 -f "dora coordinator" 2>/dev/null || true
sleep 2
dora up >/dev/null 2>&1 || true
# POLL only — never re-run `dora up` in the loop (a second `dora up` spawns a
# second daemon, and two daemons co-spawn the dataflow -> two MuJoCo windows).
ready=0
for _ in $(seq 1 20); do dora list >/dev/null 2>&1 && { ready=1; break; }; sleep 1; done
[ "$ready" = 1 ] || die "dora coordinator never came up (try: dora destroy && dora up)"

echo "[mujoco-standalone] starting dataflow (Ctrl-C to stop)…"
cd "$RUN_DIR"
dora start "$YML" --attach
