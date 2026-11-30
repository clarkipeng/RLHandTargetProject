#!/bin/bash
# Run Unity 2022.3 in batchmode at nice 10. Run it through the machine queue (~/.agentworld/bin/heavy), which keeps
# jobs from overrunning memory together; this script takes no lock of its own (a waiting lock holds a queue slot idle).
# Usage: tools/unity.sh [unity args...]   (-batchmode -nographics -projectPath are added for you;
#        pass --graphics to drop -nographics, e.g. for captures that need a render target)
set -euo pipefail
UNITY="${UNITY:-/Applications/Unity/Hub/Editor/2022.3.62f3/Unity.app/Contents/MacOS/Unity}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

gfx=(-nographics)
args=()
for a in "$@"; do
  if [[ "$a" == --graphics ]]; then gfx=(); else args+=("$a"); fi
done


nice -n 10 "$UNITY" -batchmode ${gfx[@]+"${gfx[@]}"} -disable-audio -projectPath "$ROOT" ${args[@]+"${args[@]}"}
