#!/bin/bash
# Build the Windows training player (blocking). Prints compiler errors and the builder's summary.
# The previous log is removed first, so a run that never reaches Unity (a failed sync) prints its own error, never an old success.
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"; mkdir -p ml/results
LOG="${BUILD_LOG:-$ROOT/ml/results/build.log}"; OUT="${LOG%.log}.out"
rm -f "$LOG"
"${UNITY:-tools/win/unity.sh}" -executeMethod Training.Editor.TrainingBuilder.BuildFromCommandLine \
  -out "${WIN_ROOT:-/mnt/c/agentworld/rlhand}/Builds/Throw/Throw.exe" -logFile "$LOG" > "$OUT" 2>&1
code=$?
if [[ -f "$LOG" ]]; then grep -E "error CS|\[train\]|No valid|^[A-Za-z]*Exception" "$LOG" | sort -u | head -20
else tail -5 "$OUT"; (( code )) || code=1; fi
echo "build exit $code"; exit $code
