#!/bin/bash
# gated.sh passes a stop on to the trainer as SIGINT, so mlagents-learn saves before exiting: a stand-in trainer
# (Python behind nice, as in train.sh) must see KeyboardInterrupt within seconds of gated.sh getting SIGTERM.
#   tools/train/test_gated.sh
set -u
gated="$(cd "$(dirname "$0")" && pwd)/gated.sh"
dir="$(mktemp -d)"; trap 'rm -rf "$dir"' EXIT
cd "$dir"
"$gated" run nice -n 5 python3 -c '
import time
print("ready", flush=True)
try: time.sleep(60)
except KeyboardInterrupt: print("saved", flush=True)' > out 2>&1 &
pid=$!
for _ in $(seq 50); do grep -q ready out && break; sleep 0.1; done
kill -TERM "$pid"
for _ in $(seq 50); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
if grep -q saved out; then echo ok; else echo "FAIL: the trainer never saw SIGINT"; pkill -f 'time.sleep\(60\)'; exit 1; fi
