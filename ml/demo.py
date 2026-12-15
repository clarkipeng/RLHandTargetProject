"""Play probe swings in the real throwing environment, to measure them or to record them as ML-Agents demonstrations.

    uv run python demo.py --az -46 --dist 44 --cases l50s6:-6,l50s6:-4 --out cases.jsonl [--demo-dir /mnt/c/.../demos]

A swing is a plan from demo_plans.json (ml/probe.py's open-loop search: 40 knots x 6 swing joints, one per decision, in the policy's own
raw action space). Here it plays the training environment exactly as the policy would (held ball, real release): the fingers hold the
ball until decision round(at / DT) + rel, where `at` is the probe's best-release time, and are fully open (raw +1) from then on.
A case is swing:rel. The target goes to azimuth --az, --dist out, height --y (the environment's demo_az / demo_dist / demo_y), so
a swing can be paired with a target it lands on that is not one of the held-out azimuths. One episode per case, in order, on one arena.
With --demo-dir the player also records every episode as a .demo file (ArenaSpawner -demoDir; BC and GAIL read them).
Each result line carries the episode's [eval] numbers (hit, thrown, vrel, backswing).
"""
import argparse, json, os, subprocess, time
from pathlib import Path

import numpy as np
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel

from eval import parse_log
from probe import HOLD, DT, SWING

HERE = Path(__file__).resolve().parent
SHIM = HERE.parent / "tools" / "train" / "player"
PLANS = json.loads((HERE / "demo_plans.json").read_text())
N_ACTIONS, FINGERS = 15, slice(SWING, 15)
# The training environment of far_sectors (ml/config/far_sectors.yaml), minus the curriculum, plus eval_target 6 (final lesson, fixed
# placement seed) with the target moved by demo_*: what the policy plays and what a swing's carry was searched in.
ENV = dict(eval_target=6, lesson=3, start_held=1, held_close=-1, ped_y=-14.5, froude=1, world_scale=0.037037037, gravity_scale=1,
           pose_relative=1, speed_predict=1, arm_limits=1, reach_threshold=0.3, reach_sectors=4, reach_start=40, reach_max=92)


def actions(swing, rel, length=90):
    """Raw actions per decision: the swing's knots interpolated one per decision (ml/probe.py knot_plan), the fingers open at release."""
    p = PLANS[swing]
    P = np.array(p["plan"]).reshape(p["knots"], SWING)
    rows = np.zeros((length, N_ACTIONS), np.float32)
    rows[:, 3] = 1.0                                        # the rest pose: elbow straight, everything else 0 (probe.py)
    t = np.arange(length) * DT
    for j in range(SWING): rows[:, j] = np.interp(t, HOLD + np.arange(p["knots"]) * DT, P[:, j])
    release = int(round(p["at"] / DT)) + rel
    rows[release:, FINGERS] = 1.0
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--player", default=os.environ.get("THROW_PLAYER"), help="Windows training player (.exe); default $THROW_PLAYER")
    ap.add_argument("--cases", required=True, help="swing:rel,swing:rel,...  (swing is a key of demo_plans.json)")
    ap.add_argument("--az", type=float, required=True)
    ap.add_argument("--dist", type=float, required=True)
    ap.add_argument("--y", type=float, default=-2.0)
    ap.add_argument("--demo-dir", help="record the episodes as .demo files here (a /mnt/c path)")
    ap.add_argument("--port", type=int, default=6400)
    ap.add_argument("--out", required=True, help="appends one JSON line per case")
    a = ap.parse_args()
    cases = [(c.split(":")[0], int(c.split(":")[1])) for c in a.cases.split(",")]
    plans = [actions(s, r) for s, r in cases]
    os.environ["THROW_PLAYER"] = a.player
    os.environ["THROW_ARENAS"] = "1"
    os.environ["THROW_EXTRA"] = f"-demoDir {subprocess.check_output(['wslpath', '-w', a.demo_dir], text=True).strip()}" if a.demo_dir else ""   # the shim converts only its own arguments
    params, engine = EnvironmentParametersChannel(), EngineConfigurationChannel()
    log = HERE / "results" / f"demo_player_{a.port}.log"
    log.parent.mkdir(exist_ok=True)
    if log.exists(): log.unlink()
    env = UnityEnvironment(str(SHIM), base_port=a.port, side_channels=[params, engine], no_graphics=True,
                           additional_args=["-logFile", str(log)], timeout_wait=180)
    engine.set_configuration_parameters(time_scale=50.0, target_frame_rate=-1, capture_frame_rate=0)
    for k, v in {**ENV, "demo_az": a.az, "demo_dist": a.dist, "demo_y": a.y}.items(): params.set_float_parameter(k, float(v))
    env.reset()
    name = list(env.behavior_specs)[0]
    done, phase = 0, 0
    try:
        while done < len(plans):
            dec, term = env.get_steps(name)
            if len(term) > 0:
                done += 1; phase = 0
                if done == len(plans): break
            if len(dec) > 0:
                p = plans[done]
                env.set_actions(name, ActionTuple(continuous=p[min(phase, len(p) - 1)][None, :]))
                phase += 1
            env.step()
    finally:
        try: env.close()
        except Exception: pass
    time.sleep(2)
    rows = parse_log(log)
    print(f"{len(rows)} episodes for {len(cases)} cases")
    with open(a.out, "a") as fh:
        for (s, r), row in zip(cases, rows):
            row = {"swing": s, "rel": r, "az": a.az, "dist": a.dist, "y": a.y, **{k: row[k] for k in ("hit", "throw", "thrown", "vrel", "backswing", "gap")}}
            fh.write(json.dumps(row) + "\n")
            print(row)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
