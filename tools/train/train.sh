#!/bin/bash
# Headless PPO training of the throw curriculum on this PC: Windows training players, Linux mlagents-learn.
#   tools/train/train.sh <run_id> [--build] [--resume] [--envs 6] [--arenas 8]
# Builds the Windows player when it is missing (or with --build), then runs mlagents-learn in the background.
# WIN_ROOT (default /mnt/c/agentworld/rlhand) is the Windows mirror that tools/win/sync.sh fills and the player is built in. Sessions sharing it
# overwrite each other's source and build (2026-12-02: a probe trained on another session's player, without its branch's terms); a session that
# changes C# sets its own, e.g. WIN_ROOT=/mnt/c/agentworld/rlhand_<name>, for both build.sh and train.sh.
# The trainer's network runs on the CPU with 8 threads (ml/learn.py): measured by tools/train/bench_trainer.py (5 reps x 3 timed
# rounds of 65536 steps), RSS 0.88 GB against 1.86 GB on the GPU, and 10.29 s per round (median) against 9.86 s: 4% slower in the median.
# Live, at the same load (tools/train/ab_device.sh gravity_energy, 12 envs, 2026-12-02): 1009 and 1166 steps/s on the CPU against
# 1044 and 1126 on the GPU (pairs within 4% either way), trainer RSS 1081 MB (PSS 854) against 1799 MB (PSS 1583).
# It always runs under the machine queue (~/.agentworld/bin/heavy --ram, asking TRAIN_RAM, default 2G):
# at each checkpoint tools/train/gated.sh asks the queue whether a waiting job needs the room, and if so the trainer
# saves and exits and the run queues again and resumes from that checkpoint.
# Watch it: tail -f ml/results/logs/<run_id>.log ; TensorBoard: tools/train/board.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
RUN="${1:?usage: train.sh <run_id> [--build] [--resume | --init <run>] [--envs N] [--arenas N] [--config throw.yaml] [--base-port 5005]}"; shift
# Memory: each player is about 110 MB; 12 environments keep the project under about 3 GB.
BUILD=0; RESUME=(); ENVS=12; ARENAS=8; CONFIG=throw.yaml; PORT=5005
while [[ $# -gt 0 ]]; do
  case "$1" in
    --build) BUILD=1 ;;
    --resume) RESUME=(--resume) ;;
    --init) RESUME=(--initialize-from "$2"); shift ;;
    --envs) ENVS="$2"; shift ;;
    --arenas) ARENAS="$2"; shift ;;
    --config) CONFIG="$2"; shift ;;          # another file in ml/config (e.g. throw_windup_bonus.yaml)
    --base-port) PORT="$2"; shift ;;         # a second run at the same time needs its own ports
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac; shift
done
WIN_ROOT="${WIN_ROOT:-/mnt/c/agentworld/rlhand}"
PLAYER="$WIN_ROOT/Builds/Throw/Throw.exe"
if [[ $BUILD == 1 || ! -f "$PLAYER" ]]; then
  echo "== build the training player"
  tools/train/build.sh || exit 1
fi
# Each run trains on its own copy of the player, taken fresh at every start that is not a --resume: the shared build is
# rebuilt by any worktree, and a player built without this branch's terms would train without them and say nothing. A
# resume keeps the copy, so a run trains on one player throughout; a new run under an old id gets the current build
# (2026-12-03: a stand probe reusing its id ran the previous probe's copy, without the change it was testing).
RUN_PLAYER="$WIN_ROOT/Builds/runs/$RUN"
if [[ $BUILD == 1 || "${RESUME[*]}" != --resume || ! -f "$RUN_PLAYER/Throw.exe" ]]; then
  rm -rf "$RUN_PLAYER"; mkdir -p "$RUN_PLAYER"
  cp -a "$(dirname "$PLAYER")"/{Throw.exe,Throw_Data,MonoBleedingEdge,UnityPlayer.dll} "$RUN_PLAYER/"
  echo "player copied to $RUN_PLAYER"
fi
PLAYER="$RUN_PLAYER/Throw.exe"
mkdir -p ml/results/logs
"$ROOT/tools/win/keepawake.sh" # Windows Modern Standby would freeze the players overnight
export THROW_PLAYER="$PLAYER" THROW_ARENAS="$ARENAS"
MAX_STEPS="$(awk '/max_steps:/{printf "%d", $2; exit}' "ml/config/$CONFIG")"
QUEUE=("$HOME/.agentworld/bin/heavy" --ram "${TRAIN_RAM:-2G}" -- "$ROOT/tools/train/gated.sh" "$RUN" "${MAX_STEPS:?no max_steps in ml/config/$CONFIG}")

chunk() {   # one mlagents-learn run; the arguments are its resume flags (--resume, --initialize-from <run>, or none)
  cd "$ROOT"
  # A resume that dies while loading saves a fresh step-0 state over the run's own; keep a copy of the real one.
  if [[ -f "ml/results/$RUN/Throw/checkpoint.pt" ]] && python3 - "ml/results/$RUN/run_logs/training_status.json" <<'PY'
import json, sys
try: sys.exit(0 if json.load(open(sys.argv[1]))["Throw"]["checkpoints"][-1]["steps"] > 0 else 1)
except Exception: sys.exit(1)
PY
  then
    mkdir -p "ml/results/$RUN/backup" && cp "ml/results/$RUN/Throw/checkpoint.pt" "ml/results/$RUN/run_logs/training_status.json" "ml/results/$RUN/backup/"
  fi
  # The distance ramp lives in the players: a resumed run starts them at the reaches it had got to, one per azimuth sector (Task/Reach0..).
  THROW_EXTRA=""
  if [[ ${1:-} == --resume ]]; then
    reach="$(cd ml && uv run python stats.py "results/$RUN" Task/Reach{0..11} 2>/dev/null | awk 'NR>1{printf "%s%s", s, $NF; s=","}')"
    [[ -n "$reach" ]] && THROW_EXTRA="-reachStart $reach" && echo "resuming at reach $reach"
  fi
  export THROW_EXTRA
  # Unity players at below-normal priority, like every other Unity process on this PC.
  ( sleep 90; /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -Command \
      'Get-Process Throw -ErrorAction SilentlyContinue | % { $_.PriorityClass = "BelowNormal" }' >/dev/null 2>&1 ) &
  cd ml
  # The trainer runs on the CPU and never sees the GPU: a checkpoint whose tensors are tagged cuda (Adam's step counters keep the device
  # they were saved from) then fails to load instead of allocating on a card other jobs hold (far_reach64 died there, CUDA out of memory).
  "${QUEUE[@]}" nice -n 5 env CUDA_VISIBLE_DEVICES= uv run --project gpu python learn.py "config/$CONFIG" --base-port "$PORT" \
    --env ../tools/train/player --num-envs "$ENVS" --run-id "$RUN" --results-dir results --torch-device cpu "$@"
}

(
  flags=(${RESUME[@]+"${RESUME[@]}"})
  while true; do
    rc=0; chunk ${flags[@]+"${flags[@]}"} || rc=$?
    # 75 is gated.sh's: the run gave its place up (at a checkpoint, or at once for a game), so (after the game) queue and resume. Anything else (finished, stopped, crashed) ends it.
    [[ $rc == 75 ]] || exit $rc
    if "$ROOT/tools/win/in_game.sh"; then
      echo "== waiting for the PI to leave the game"
      while "$ROOT/tools/win/in_game.sh"; do P=60; sleep $P; done
      echo "== the game is over"
    fi
    echo "== queueing to resume"; flags=(--resume)
  done
) >> "ml/results/logs/$RUN.log" 2>&1 < /dev/null &
echo $! > "ml/results/logs/$RUN.pid"
echo "training $RUN (pid $(cat "ml/results/logs/$RUN.pid"), under the queue gate): tail -f ml/results/logs/$RUN.log"
