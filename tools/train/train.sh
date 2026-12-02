#!/bin/bash
# Headless PPO training of the throw curriculum on this PC: Windows training players, Linux mlagents-learn.
#   tools/train/train.sh <run_id> [--build] [--resume] [--envs 6] [--arenas 8]
# Builds the Windows player when it is missing (or with --build), then runs mlagents-learn in the background.
# The trainer's network always runs on the CPU: this 256x3 net trains no slower there (tools/train/bench_trainer.py), and the
# CUDA context alone held about 1 GB of host memory (RSS 1.86 GB on cuda, 0.88 GB on cpu) and a slice of the card.
# With --gpu it runs under the machine queue (~/.agentworld/bin/heavy --ram, asking TRAIN_RAM, default 2G):
# at each checkpoint tools/train/gated.sh asks the queue whether a waiting job needs the room, and if so the trainer
# saves and exits and the run queues again and resumes from that checkpoint.
# Watch it: tail -f ml/results/logs/<run_id>.log ; TensorBoard: tools/train/board.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
RUN="${1:?usage: train.sh <run_id> [--build] [--resume | --init <run>] [--envs N] [--arenas N] [--gpu] [--config throw.yaml] [--base-port 5005]}"; shift
# Memory: each player is about 110 MB; 12 environments keep the project under about 3 GB.
BUILD=0; RESUME=(); ENVS=12; ARENAS=8; QUEUE=0; PROJECT=(); CONFIG=throw.yaml; PORT=5005
while [[ $# -gt 0 ]]; do
  case "$1" in
    --build) BUILD=1 ;;
    --resume) RESUME=(--resume) ;;
    --init) RESUME=(--initialize-from "$2"); shift ;;
    --envs) ENVS="$2"; shift ;;
    --arenas) ARENAS="$2"; shift ;;
    --config) CONFIG="$2"; shift ;;          # another file in ml/config (e.g. throw_windup_bonus.yaml)
    --base-port) PORT="$2"; shift ;;         # a second run at the same time needs its own ports
    --gpu) QUEUE=1; PROJECT=(--project gpu) ;;   # the shared queue and checkpoint gate, with the pinned PyTorch of ml/gpu
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac; shift
done
WIN_ROOT=/mnt/c/agentworld/rlhand
PLAYER="$WIN_ROOT/Builds/Throw/Throw.exe"
if [[ $BUILD == 1 || ! -f "$PLAYER" ]]; then
  echo "== build the training player"
  tools/train/build.sh || exit 1
fi
# Each run trains on its own copy of the player, taken at its first launch (or with --build): the shared build is
# rebuilt by any worktree, and a player built without this branch's terms would train without them and say nothing.
RUN_PLAYER="$WIN_ROOT/Builds/runs/$RUN"
if [[ $BUILD == 1 || ! -f "$RUN_PLAYER/Throw.exe" ]]; then
  rm -rf "$RUN_PLAYER"; mkdir -p "$RUN_PLAYER"
  cp -a "$(dirname "$PLAYER")"/{Throw.exe,Throw_Data,MonoBleedingEdge,UnityPlayer.dll} "$RUN_PLAYER/"
  echo "player copied to $RUN_PLAYER"
fi
PLAYER="$RUN_PLAYER/Throw.exe"
mkdir -p ml/results/logs
"$ROOT/tools/win/keepawake.sh" # Windows Modern Standby would freeze the players overnight
export THROW_PLAYER="$PLAYER" THROW_ARENAS="$ARENAS"
GPU=()
if [[ $QUEUE == 1 ]]; then
  MAX_STEPS="$(awk '/max_steps:/{printf "%d", $2; exit}' "ml/config/$CONFIG")"
  GPU=("$HOME/.agentworld/bin/heavy" --ram "${TRAIN_RAM:-2G}" -- "$ROOT/tools/train/gated.sh" "$RUN" "${MAX_STEPS:?no max_steps in ml/config/$CONFIG}")
fi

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
  # The distance ramp lives in the players: a resumed run starts them at the reach it had got to.
  THROW_EXTRA=""
  if [[ ${1:-} == --resume ]]; then
    reach="$(cd ml && uv run python stats.py "results/$RUN" Task/Reach 2>/dev/null | awk 'NR==2{print $NF}')"
    [[ -n "$reach" ]] && THROW_EXTRA="-reachStart $reach" && echo "resuming at reach $reach"
  fi
  export THROW_EXTRA
  # Unity players at below-normal priority, like every other Unity process on this PC.
  ( sleep 90; /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -Command \
      'Get-Process Throw -ErrorAction SilentlyContinue | % { $_.PriorityClass = "BelowNormal" }' >/dev/null 2>&1 ) &
  cd ml
  ${GPU[@]+"${GPU[@]}"} nice -n 5 uv run ${PROJECT[@]+"${PROJECT[@]}"} mlagents-learn "config/$CONFIG" --base-port "$PORT" \
    --env ../tools/train/player --num-envs "$ENVS" --run-id "$RUN" --results-dir results --torch-device cpu "$@"
}

(
  flags=(${RESUME[@]+"${RESUME[@]}"})
  while true; do
    rc=0; chunk ${flags[@]+"${flags[@]}"} || rc=$?
    # 75 is gated.sh's: the run gave the GPU up at a checkpoint, so queue and resume. Anything else (finished, stopped, crashed) ends it.
    [[ ${GPU[0]:-} && $rc == 75 ]] || exit $rc
    echo "== queueing for the GPU to resume"; flags=(--resume)
  done
) >> "ml/results/logs/$RUN.log" 2>&1 < /dev/null &
echo $! > "ml/results/logs/$RUN.pid"
echo "training $RUN (pid $(cat "ml/results/logs/$RUN.pid")${GPU[0]:+, under the GPU gate}): tail -f ml/results/logs/$RUN.log"
