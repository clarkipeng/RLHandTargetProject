#!/bin/bash
# win/unity.sh works in a fresh worktree (no ml/.venv yet): it hands Unity a real Linux ffmpeg for -wslFfmpeg,
# passes -logFile -, saves Unity's stdout at the requested log path, and always runs inside the machine queue (it entered heavy
# itself: train.sh --build ran Unity unqueued for 7 h, 2026-12-04). Stubs stand in for Unity.exe, PowerShell and heavy.
#   tools/win/test_unity.sh
set -u
SRC="$(cd "$(dirname "$0")/../.." && pwd)"
dir="$(mktemp -d)"; trap 'rm -rf "$dir"' EXIT
mkdir -p "$dir/repo/tools/win" "$dir/repo/ml" "$dir/mirror"
cp "$SRC/tools/win/unity.sh" "$SRC/tools/win/sync.sh" "$dir/repo/tools/win/"
cp "$SRC/ml/pyproject.toml" "$SRC/ml/uv.lock" "$dir/repo/ml/"
mkdir -p "$dir/repo/ml/results/run"; echo x > "$dir/repo/ml/results/run/checkpoint.pt"   # results never reach the mirror (they filled C:, 2026-12-04)
[[ -f "$SRC/ml/.python-version" ]] && cp "$SRC/ml/.python-version" "$dir/repo/ml/"
printf '#!/bin/bash\nprintf "%%s\\n" "$@"\n' > "$dir/unity"; chmod +x "$dir/unity"
printf '#!/bin/bash\ntouch "%s/queued"; shift; AGENTWORLD_GATE_JOB=stub exec "$@"\n' "$dir" > "$dir/heavy"; chmod +x "$dir/heavy"
env -u AGENTWORLD_GATE_JOB HEAVY="$dir/heavy" UNITY="$dir/unity" PS=true WIN_ROOT="$dir/mirror" "$dir/repo/tools/win/unity.sh" -quit -logFile "$dir/logs/u.log" > "$dir/out" 2>&1
rc=$?
ff="$(grep -A1 -x -- -wslFfmpeg "$dir/logs/u.log" 2>/dev/null | tail -1)"
[[ -e "$dir/queued" ]] || { echo "FAIL: unity.sh ran Unity outside the machine queue"; exit 1; }
[[ -e "$dir/mirror/ml/results" ]] && { echo "FAIL: sync.sh copied ml/results into the mirror"; exit 1; }
if [[ $rc -eq 0 && -x "$ff" ]] && grep -qx -- - "$dir/logs/u.log"; then echo ok
else echo "FAIL: rc=$rc, ffmpeg '${ff}'"; cat "$dir/out"; exit 1; fi
