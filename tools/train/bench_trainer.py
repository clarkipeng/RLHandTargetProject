"""Replays the mlagents-learn trainer's work on synthetic data and prints its memory and speed.
  ml/gpu/.venv/bin/python tools/train/bench_trainer.py [--config ml/config/gravity_energy.yaml] [--device cuda|cpu]
                                                       [--rounds 3] [--obs 130] [--act 15] [--threads N]
One round = buffer_size (65536) steps plus one trajectory of the trainer's work: 683 policy evaluations of 96 agents, 512 trajectories of
128 steps processed into the update buffer, then one update. Prints one JSON line: RSS (MB) after each round, the peak,
and seconds per round. No environment and no training run: compare variants by running it with different env
(MALLOC_*) or flags. Threads are ml/learn.py's, as in training, unless --threads says otherwise. Sizes default to the throw task's (130 observations, 15 continuous actions)."""
import argparse, json, os, resource, sys, time
import numpy as np, torch, yaml

ap = argparse.ArgumentParser()
ap.add_argument("--config", default=os.path.join(os.path.dirname(__file__), "../../ml/config/gravity_energy.yaml"))
ap.add_argument("--device", default="cuda"); ap.add_argument("--rounds", type=int, default=3)
ap.add_argument("--obs", type=int, default=130); ap.add_argument("--act", type=int, default=15)
ap.add_argument("--threads", type=int, default=0); ap.add_argument("--agents", type=int, default=96)
a = ap.parse_args()

def rss():
    for l in open("/proc/self/status"):
        if l.startswith("VmRSS"): return int(l.split()[1]) / 1024

from mlagents.plugins.trainer_type import register_trainer_plugins
from mlagents.trainers.settings import RunOptions
from mlagents.trainers.ppo.trainer import PPOTrainer
from mlagents.trainers.behavior_id_utils import BehaviorIdentifiers
from mlagents.trainers.trajectory import Trajectory, AgentExperience
from mlagents.trainers.torch_entities.action_log_probs import LogProbsTuple
from mlagents_envs.base_env import ActionSpec, BehaviorSpec, ObservationSpec, DimensionProperty, ObservationType, DecisionSteps, ActionTuple
from mlagents.torch_utils import set_torch_config
from mlagents.trainers.settings import TorchSettings
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../../ml"))
import learn  # noqa: F401  (sets the training thread count)

register_trainer_plugins()
ts = RunOptions.from_dict(yaml.safe_load(open(a.config))).behaviors["Throw"]
set_torch_config(TorchSettings(device=a.device))   # also sets the thread count the trainer runs with
if a.threads: torch.set_num_threads(a.threads)
tr = PPOTrainer("Throw", 0, ts, True, False, 0, "/tmp/bench_trainer_results")
spec = BehaviorSpec([ObservationSpec((a.obs,), (DimensionProperty.NONE,), ObservationType.DEFAULT, "o")], ActionSpec.create_continuous(a.act))
bid = BehaviorIdentifiers.from_name_behavior_id("Throw?team=0")
pol = tr.create_policy(bid, spec)
tr.add_policy(bid, pol)
rng = np.random.default_rng(0)
N, T, B = a.agents, ts.time_horizon, ts.hyperparameters.buffer_size
ids = np.arange(N, dtype=np.int32)

def decision():
    return DecisionSteps([rng.standard_normal((N, a.obs), dtype=np.float32)], np.zeros(N, np.float32), ids,
                         None, np.zeros(N, np.int32), np.zeros(N, np.float32))

def traj(i):
    steps = [AgentExperience(obs=[rng.standard_normal(a.obs, dtype=np.float32)], reward=float(rng.random()), done=False,
                action=ActionTuple(continuous=rng.standard_normal(a.act, dtype=np.float32), discrete=np.zeros(0, np.int32)),
                action_probs=LogProbsTuple(continuous=rng.standard_normal(a.act, dtype=np.float32), discrete=np.zeros(0, np.float32)),
                action_mask=None, prev_action=np.zeros(a.act, np.float32), interrupted=False, memory=None,
                group_status=[], group_reward=0.0) for _ in range(T)]
    return Trajectory(steps=steps, agent_id="a%d" % i, next_obs=[rng.standard_normal(a.obs, dtype=np.float32)],
                      next_group_obs=[], behavior_id="Throw?team=0")

trajs = [traj(i) for i in range(B // T + 1)]   # the update fires once the buffer holds more than buffer_size   # built once: producing experience is the environment's work, not the trainer's
decs = [decision() for _ in range(16)]
secs, rsss = [], []
for r in range(a.rounds):
    t0 = time.perf_counter()
    for k in range(len(trajs) * T // N): pol.get_action(decs[k % len(decs)], 0)
    for tj in trajs: tr._process_trajectory(tj)
    assert tr._is_ready_update()
    tr._update_policy(); tr._clear_update_buffer()
    secs.append(time.perf_counter() - t0); rsss.append(rss())
print(json.dumps(dict(device=a.device, threads=torch.get_num_threads(), arena=os.environ.get("MALLOC_ARENA_MAX"),
    trim_thr=os.environ.get("MALLOC_TRIM_THRESHOLD_"), mmap_thr=os.environ.get("MALLOC_MMAP_THRESHOLD_"),
    rss_mb=[round(x) for x in rsss], peak_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024),
    sec_per_round=[round(x, 2) for x in secs])))
