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
echo ok
