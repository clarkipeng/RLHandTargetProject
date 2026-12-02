#!/bin/bash
# The trainer always runs on the CPU (RSS 0.88 GB against 1.86 GB on cuda, same speed: tools/train/bench_trainer.py),
# and the queue asks for host RAM only, never video memory.
#   tools/train/test_train.sh
f="$(cd "$(dirname "$0")" && pwd)/train.sh"
grep -q -- '--torch-device cpu' "$f" || { echo "FAIL: train.sh does not pass --torch-device cpu"; exit 1; }
if grep -q -e '--torch-device cuda' -e 'DEVICE=cuda' -e '--vram' "$f"; then echo "FAIL: train.sh still asks for cuda or video memory"; exit 1; fi
echo ok
