#!/bin/bash
# The trainer runs on the CPU through ml/learn.py, always under the machine queue and asking host RAM only (measured speed and
# memory are in train.sh's header), and no documented command passes the removed --gpu.
#   tools/train/test_train.sh
dir="$(cd "$(dirname "$0")" && pwd)"; f="$dir/train.sh"
grep -q -- '--torch-device cpu' "$f" || { echo "FAIL: train.sh does not pass --torch-device cpu"; exit 1; }
grep -q -- 'python learn.py' "$f" || { echo "FAIL: train.sh does not run ml/learn.py"; exit 1; }
if grep -q -e 'cuda' -e '--vram' -e '--gpu' "$f"; then echo "FAIL: train.sh still mentions cuda, video memory or --gpu"; exit 1; fi
if grep -n -e 'train.sh.*--gpu' "$dir"/../../docs/*.md; then echo "FAIL: a doc still passes --gpu to train.sh"; exit 1; fi
# ab_device.sh stops each trainer with a group SIGINT it has restored: a SIGINT to the trainer alone or a SIGTERM left the
# Windows players running (2026-12-02), and a script's background job starts with SIGINT ignored.
a="$dir/ab_device.sh"
grep -q 'env --default-signal=INT setsid' "$a" || { echo "FAIL: ab_device.sh does not restore SIGINT and start its own group"; exit 1; }
grep -q 'kill -INT -- -\$pid' "$a" || { echo "FAIL: ab_device.sh does not send SIGINT to the trainer's group"; exit 1; }
if grep -qE 'kill (-TERM |-INT )?\$pid' "$a"; then echo "FAIL: ab_device.sh signals the trainer alone"; exit 1; fi
# A run that is not a --resume takes a fresh copy of the player: a new run under an old id kept the old copy (2026-12-03).
grep -q 'if \[\[ \$BUILD == 1 || "\${RESUME\[\*\]}" != --resume || ! -f "\$RUN_PLAYER/Throw.exe" \]\]' "$f" || { echo "FAIL: train.sh does not refresh the run's player copy on every start that is not a --resume"; exit 1; }
# Pausing while the PI is in a game (tools/win/in_game.sh): gated.sh saves and exits 75 on it, train.sh waits before it queues again.
g="$dir/gated.sh"
grep -q 'win/in_game.sh' "$g" && grep -q 'the PI is in a game: saving and pausing"; yielded=1; kill -INT "\$child"' "$g" || { echo "FAIL: gated.sh does not yield on in_game"; exit 1; }
grep -q 'while "\$ROOT/tools/win/in_game.sh"; do P=60; sleep \$P' "$f" || { echo "FAIL: train.sh does not wait on in_game before queueing again"; exit 1; }
# The decision on fixture rects: "<process l t r b  monitor l t r b  primary>", a 1920x1080 primary and a second monitor to its right.
g=("$dir/../win/in_game.sh" --line)
chk() { "${g[@]}" "$2"; local rc=$?; [[ $rc == $1 ]] || { echo "FAIL: in_game decided $rc (wanted $1) on: $2"; exit 1; }; }
chk 0 "game 0 0 1920 1080 0 0 1920 1080 1"             # fullscreen
chk 0 "game -1 -1 1921 1081 0 0 1920 1080 1"           # borderless, a little over
chk 1 "chrome -8 -8 1928 1032 0 0 1920 1080 1"         # maximized: stops at the taskbar
chk 1 "game 100 100 1380 820 0 0 1920 1080 1"          # windowed
chk 1 "explorer 0 0 1920 1080 0 0 1920 1080 1"         # the desktop
chk 1 "LockApp 0 0 1920 1080 0 0 1920 1080 1"          # the lock screen
chk 1 "game 1920 0 3840 1080 1920 0 3840 1080 0"       # fullscreen on the second monitor
chk 1 ""                                               # no foreground window
# Every tracked script is committed executable: this repo's core.fileMode is false, so a mode-644 script ran only where someone had
# chmodded it by hand, and train.sh calling in_game.sh in a fresh checkout would fail (126) and read as "not in game" (2026-12-02).
bad="$(git -C "$dir" ls-files -s -- ':/*.sh' | awk '$1 != "100755" {print $4}')"
[[ -z "$bad" ]] || { echo "FAIL: committed without the executable bit (git update-index --chmod=+x): $bad"; exit 1; }
echo ok
