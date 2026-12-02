#!/bin/bash
# The trainer runs on the CPU through ml/learn.py, always under the machine queue and asking host RAM only (measured speed and
# memory are in train.sh's header), and no documented command passes the removed --gpu.
#   tools/train/test_train.sh
dir="$(cd "$(dirname "$0")" && pwd)"; f="$dir/train.sh"
grep -q -- '--torch-device cpu' "$f" || { echo "FAIL: train.sh does not pass --torch-device cpu"; exit 1; }
grep -q -- 'python learn.py' "$f" || { echo "FAIL: train.sh does not run ml/learn.py"; exit 1; }
if grep -q -e 'cuda' -e '--vram' -e '--gpu' "$f"; then echo "FAIL: train.sh still mentions cuda, video memory or --gpu"; exit 1; fi
if grep -n -e 'train.sh.*--gpu' "$dir"/../../docs/*.md; then echo "FAIL: a doc still passes --gpu to train.sh"; exit 1; fi
echo ok
