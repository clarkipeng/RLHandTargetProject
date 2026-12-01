#!/bin/bash
# build.sh never reports an earlier build's success: a stale log with "[train] build Succeeded" and a Unity step
# that fails before writing a log (the sync ran out of memory) must print the failure and exit non-zero.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
printf '[train] build Succeeded -> old\n' > "$tmp/build.log"
printf '#!/bin/bash\necho "rsync error: error in file IO (code 11)"; exit 11\n' > "$tmp/unity"; chmod +x "$tmp/unity"
out="$(BUILD_LOG="$tmp/build.log" UNITY="$tmp/unity" "$here/build.sh")" && { echo "FAIL: exit 0"; exit 1; }
grep -q "Succeeded" <<<"$out" && { echo "FAIL: printed the stale success"; exit 1; }
grep -q "rsync error" <<<"$out" || { echo "FAIL: did not print the failure"; exit 1; }
printf '#!/bin/bash\nfor ((i=1;i<=$#;i++)); do [[ ${!i} == -logFile ]] && { j=$((i+1)); echo "[train] build Succeeded -> new" > "${!j}"; }; done; exit 0\n' > "$tmp/unity"
out="$(BUILD_LOG="$tmp/build.log" UNITY="$tmp/unity" "$here/build.sh")"
grep -q "Succeeded -> new" <<<"$out" || { echo "FAIL: fresh success not printed"; exit 1; }
echo ok
