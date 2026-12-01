#!/bin/bash
# Runs inside the PC's GPU gate (~/.agentworld/bin/gpu, which sets AGENTWORLD_GPU_JOB): starts the training command,
# and at each new checkpoint of run <run_id> asks `gpu should-yield`. When a waiting job needs the room it sends the
# trainer SIGINT (mlagents-learn saves and exits) and exits 75, so train.sh queues again and resumes.
# The trainer starts with SIGINT at its default (a background job of a script, and anything this script inherits ignored,
# would leave it ignored, and Python then never installs its handler) in its own process group (set -m).
# SIGINT goes to the child alone (nice execs uv, and uv forwards it to the trainer), exactly once: sent to the group as well,
# mlagents-learn got it twice, and the second one interrupted its exit after the model save, before it writes
# configuration.yaml and run_logs/training_status.json, so every yielded run lost both.
# The checkpoint at <max_steps> is the run's last: the trainer is already finishing, so it never yields there.
#   tools/train/gated.sh <run_id> <max_steps> <command...>        (cwd: ml/)
RUN="$1"; MAX="$2"; shift 2
steps() { ls -t "results/$RUN"/*/*-[0-9]*.onnx 2>/dev/null | head -1; }   # the newest checkpoint (training_status.json is written only at exit)
set -m; python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' "$@" & child=$!; set +m
trap 'kill -INT $child 2>/dev/null' INT TERM HUP
seen="$(steps)"; yielded=0
while kill -0 "$child" 2>/dev/null; do
  sleep "${GATED_POLL:-30}" & wait $!   # a trap runs at once, not after the sleep
  now="$(steps)"
  step="${now##*-}"; step="${step%.onnx}"
  if [[ $yielded == 0 && "$now" != "$seen" ]] && (( ${step:-0} < MAX )); then
    seen="$now"
    if "$HOME/.agentworld/bin/gpu" should-yield; then
      echo "== checkpoint $now: yielding the GPU"; yielded=1; kill -INT "$child"
    fi
  fi
done
wait "$child"; rc=$?
[[ $yielded == 1 ]] && exit 75
exit $rc
