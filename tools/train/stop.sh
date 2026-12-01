#!/bin/bash
# Stop a training run (the trainer, its env workers and their Windows players). Checkpoints stay; resume with train.sh <run> --resume.
#   tools/train/stop.sh <run_id>
RUN="${1:?usage: stop.sh <run_id>}"
pkill -INT -f "[m]lagents-learn .*--run-id $RUN( |$)"
# mlagents-learn saves a checkpoint and the run status on SIGINT, which takes a minute with 12 players; kill only after 3.
timeout 180 bash -c "while pgrep -f \"[m]lagents-learn .*--run-id $RUN( |\$)\" >/dev/null; do sleep 5; done"
pkill -KILL -f "[m]lagents-learn .*--run-id $RUN( |$)"
/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -Command \
  'Get-Process Throw -ErrorAction SilentlyContinue | Stop-Process -Force' >/dev/null 2>&1
echo "stopped $RUN"
