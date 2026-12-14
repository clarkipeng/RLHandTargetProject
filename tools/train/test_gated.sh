#!/bin/bash
# gated.sh passes a stop on to the trainer as SIGINT, exactly once, so mlagents-learn saves and finishes exiting: a stand-in
# trainer (Python behind nice and uv run, as in train.sh) must see one KeyboardInterrupt within seconds of gated.sh getting
# SIGTERM, and no second one while it saves (uv forwards SIGINT, so a signal to the group as well arrived twice).
# And with the queue always asking for the room, it yields (exit 75) before any checkpoint and after one before max_steps,
# but not once the final one exists, where the trainer is already finishing (a yield there requeued a finished run).
#   tools/train/test_gated.sh
set -u
gated="$(cd "$(dirname "$0")" && pwd)/gated.sh"
dir="$(mktemp -d)"; trap 'rm -rf "$dir"' EXIT
cd "$dir"
"$gated" run 100 nice -n 5 uv run --no-project python3 -c '
import time
print("ready", flush=True)
try: time.sleep(60)
except KeyboardInterrupt:
    try: time.sleep(1); print("saved", flush=True)
    except KeyboardInterrupt: print("interrupted while saving", flush=True)' > out 2>&1 &
pid=$!
for _ in $(seq 50); do grep -q ready out && break; sleep 0.1; done
kill -TERM "$pid"
for _ in $(seq 80); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
grep -q saved out || { echo "FAIL: the trainer did not save once:"; cat out; exit 1; }

mkdir -p home/.agentworld/bin; printf '#!/bin/sh\nexit 0\n' > home/.agentworld/bin/heavy; chmod +x home/.agentworld/bin/heavy
for case in "none 75" "50 75" "100 0"; do
  set -- $case; rm -rf results
  HOME="$dir/home" GATED_POLL=0.2 "$gated" run 100 sh -c "mkdir -p results/run/Throw; [ $1 = none ] || touch results/run/Throw/Throw-$1.onnx; sleep 1" > out 2>&1
  rc=$?
  [[ $rc == "$2" ]] || { echo "FAIL: checkpoint $1 of 100: gated.sh exited $rc, want $2"; cat out; exit 1; }
done
echo ok
