#!/bin/bash
# Same-load live A/B of the trainer's device: pairs a cuda run and a cpu run, each a fresh mlagents-learn run initialised from
# <run> (its ml/config/<run>.yaml and its player copy in Builds/runs/<run>), stopped once it logs Step 200000; prints steps/s
# over 100k->200k and the trainer's RSS/PSS at 200k. Pairs run back to back so each pair shares the machine's load.
#   ~/.agentworld/bin/heavy --vram 1G --ram 2G -- tools/train/ab_device.sh <run> [pairs, default 2]
# Stopping: a background job in a script starts with SIGINT ignored, so the trainer gets it back (env --default-signal) and runs
# in its own process group (setsid); the group SIGINT reaches the env workers, as Ctrl-C does, so they close their players.
# A SIGINT to the trainer alone, or a SIGTERM, leaves the Windows players running.
set -euo pipefail
RUN="${1:?usage: ab_device.sh <run> [pairs]}"; PAIRS="${2:-2}"
cd "$(dirname "$0")/../../ml"
export THROW_PLAYER="/mnt/c/agentworld/rlhand/Builds/runs/$RUN/Throw.exe" THROW_ARENAS=8 THROW_EXTRA=""
[[ -f "$THROW_PLAYER" ]] || { echo "$THROW_PLAYER is missing: train $RUN with tools/train/train.sh first" >&2; exit 1; }
mkdir -p results/logs
for rep in $(seq "$PAIRS"); do for dev in cuda cpu; do
  run="ab_${dev}_$rep"; rm -rf "results/$run"; log="results/logs/$run.log"
  env --default-signal=INT setsid nice -n 5 gpu/.venv/bin/python learn.py "config/$RUN.yaml" --base-port 5005 --env ../tools/train/player \
    --num-envs 12 --run-id "$run" --results-dir results --initialize-from "$RUN" --torch-device "$dev" > "$log" 2>&1 &
  pid=$!
  until grep -q "Step: 200000\." "$log"; do kill -0 $pid || { echo "$run died:"; tail -5 "$log"; exit 1; }; P=5; sleep $P; done
  rss=$(awk '/^Rss:/{r=$2} /^Pss:/{p=$2} END{printf "rss %d MB pss %d MB", r/1024, p/1024}' /proc/$pid/smaps_rollup)
  t1=$(grep -o "Step: 100000\. Time Elapsed: [0-9.]*" "$log" | awk '{print $NF}')
  t2=$(grep -o "Step: 200000\. Time Elapsed: [0-9.]*" "$log" | awk '{print $NF}')
  echo "$run $(awk -v a="$t1" -v b="$t2" 'BEGIN{printf "%.0f steps/s", 100000/(b-a)}') $rss load $(cut -d' ' -f1 /proc/loadavg)"
  kill -INT -- -$pid; wait $pid || true
  # The players close after the trainer exits; under load that took over 30 s once.
  for i in $(seq 120); do pgrep -f "results.$run.run_logs" >/dev/null || break; P=1; sleep $P; done
  if pgrep -f "results.$run.run_logs" >/dev/null; then echo "$run left its players running"; exit 1; fi
  rm -rf "results/$run" "$log"
done; done
