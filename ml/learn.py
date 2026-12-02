"""mlagents-learn with 8 torch threads: mlagents caps them at 4 when it imports torch_utils, and the trainer's update runs on
the CPU (tools/train/train.sh), where 8 threads run it faster (tools/train/bench_trainer.py).
    uv run --project gpu python learn.py config/<file>.yaml --run-id <run> ...     (cwd: ml/; the arguments are mlagents-learn's)"""
import mlagents.torch_utils  # noqa: F401  (sets the thread count to the cap)
import torch
from mlagents.trainers.learn import main

THREADS = 8
torch.set_num_threads(THREADS)

if __name__ == "__main__":
    main()
