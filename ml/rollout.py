"""Record a policy's own action sequences, to replay or seed searches in probe mode (ml/probe.py --rollout / --seed).

    uv run python rollout.py results/<run>/Throw/Throw-<step>.onnx --episodes 48 --arenas 1 --out rollouts.npz [--set k=v]

Runs the player as eval.py does (deterministic actions, the run's own parameters, held-out targets) and keeps, per episode,
every decision's raw action (what the policy emits; ThrowAgent maps it to a drive target) next to the episode's [eval] line
(target index, thrown, vrel, ...). Target index t is azimuth [-50, -30, -10, 10, 30, 50][t % 6] at distance [30, 44, 58, 70][t // 6].
"""
import argparse, os, sys, time
from pathlib import Path

import numpy as np
import onnxruntime as ort
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel

from eval import SHIM, HERE, run_params, parse_log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("onnx")
    ap.add_argument("--episodes", type=int, default=48)
    ap.add_argument("--arenas", type=int, default=1)
    ap.add_argument("--port", type=int, default=6150)
    ap.add_argument("--set", action="append", default=[], metavar="K=V")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    onnx = Path(a.onnx).resolve()
    sess = ort.InferenceSession(str(onnx), providers=["CPUExecutionProvider"])
    outs = [o.name for o in sess.get_outputs()]
    out = "deterministic_continuous_actions" if "deterministic_continuous_actions" in outs else "continuous_actions"
    inp = sess.get_inputs()[0].name
    os.environ.setdefault("THROW_PLAYER", "/mnt/c/agentworld/rlhand/Builds/Throw/Throw.exe")
    os.environ["THROW_ARENAS"] = str(a.arenas)
    params, engine = EnvironmentParametersChannel(), EngineConfigurationChannel()
    log = HERE / "results" / f"rollout_player_{a.port}.log"
    if log.exists(): log.unlink()
    env = UnityEnvironment(str(SHIM), base_port=a.port, side_channels=[params, engine], no_graphics=True,
                           additional_args=["-logFile", str(log)], timeout_wait=120)
    engine.set_configuration_parameters(time_scale=50.0, target_frame_rate=-1, capture_frame_rate=0)
    for k, v in run_params(onnx).items(): params.set_float_parameter(k, v)
    params.set_float_parameter("eval_target", -2.0); params.set_float_parameter("lesson", 5.0)
    params.set_float_parameter("arm_limits", 1.0)
    for kv in a.set:
        k, v = kv.split("="); params.set_float_parameter(k, float(v))
    env.reset()
    name = list(env.behavior_specs)[0]
    cur, eps = {}, []
    try:
        while len(eps) < a.episodes:
            dec, term = env.get_steps(name)
            for aid in term.agent_id:
                if aid in cur: eps.append(np.array(cur.pop(aid)))
            if len(dec) > 0:
                act = np.clip(sess.run([out], {inp: dec.obs[0].astype(np.float32)})[0], -1, 1)
                for j, aid in enumerate(dec.agent_id): cur.setdefault(aid, []).append(act[j].copy())
                env.set_actions(name, ActionTuple(continuous=act))
            env.step()
    finally:
        env.close()
    time.sleep(1)
    rows = parse_log(log)[:len(eps)]
    eps = eps[:len(rows)]
    np.savez(a.out, **{f"raw{i}": e for i, e in enumerate(eps)}, rows=np.array(rows, dtype=object))
    for i, r in enumerate(rows):
        print(i, "target", r["target"], "dist", r["dist"], "thrown", r["thrown"], "vrel", r["vrel"], "decisions", len(eps[i]))


if __name__ == "__main__":
    sys.exit(main())
