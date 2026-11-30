#!/bin/bash
# Run the Windows Unity 2022.3.62f3 in batchmode on the Windows mirror of this project (see sync.sh),
# at below-normal priority, with no window and no audio. Run it through the PC's queue (~/.agentworld/bin/gpu); it
# takes no lock of its own (a waiting lock holds a queue slot idle).
#   tools/win/unity.sh [--graphics] [unity args...]
# Paths after -logFile/-take/-out/... may be WSL paths; arguments that start with / are converted to Windows paths.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
UNITY="${UNITY:-/mnt/c/Program Files/Unity/Hub/Editor/2022.3.62f3/Editor/Unity.exe}"
PS=/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe
WIN_PROJECT="$("$ROOT/tools/win/sync.sh")"

gfx=(-nographics)
args=()
log=/dev/stdout   # Unity writes its log to stdout (-logFile -), so a launch that fails before opening a log file still leaves its reason here
prev=
for a in "$@"; do
  if [[ "$a" == --graphics ]]; then gfx=()
  elif [[ "$prev" == -logFile ]]; then mkdir -p "$(dirname "$a")"; log="$a"; args+=(-)
  elif [[ "$a" == /* ]]; then mkdir -p "$(dirname "$a")"; args+=("$(wslpath -w "$a")")
  else args+=("$a"); fi
  prev="$a"
done
[[ "$prev" != -logFile ]] || { echo "unity.sh: -logFile needs a path" >&2; exit 2; }

WSL_FFMPEG="$(ls "$ROOT"/ml/.venv/lib/python3.10/site-packages/imageio_ffmpeg/binaries/ffmpeg-linux-* 2>/dev/null | head -1)"
[[ -n "$WSL_FFMPEG" ]] && args+=(-wslFfmpeg "$WSL_FFMPEG")
"$UNITY" -batchmode ${gfx[@]+"${gfx[@]}"} -disable-audio -projectPath "$WIN_PROJECT" ${args[@]+"${args[@]}"} > "$log" &
pid=$!
sleep 3
"$PS" -NoProfile -Command 'Get-Process Unity -ErrorAction SilentlyContinue | % { $_.PriorityClass = "BelowNormal" }' >/dev/null 2>&1 || true
wait $pid || { rc=$?; echo "unity.sh: Unity exited $rc; last lines of its log:" >&2; [[ "$log" == /dev/stdout ]] || tail -15 "$log" >&2; exit $rc; }
