"""How far can the capped arm throw the held ball, with and without a wind-up?

Runs the player in probe mode (probe=1, start_held=1): the same environment and action mapping as the policy (the ball in the
closed hand, actions relative to the start pose), driven by open-loop actions from here. Nothing is scored but the ball: every
physics step records how far the ball would carry (drag-free) if it were let go as it moves now, and the episode reports the
best (landings only inside azimuth_lo..azimuth_hi plus 5). Raw actions: 0 holds the start pose for the shoulder and the fingers
(closed on the ball); the elbow and wrist are absolute (elbow +1 straight, wrist 0 level); all in [-1, 1].
This script searches open-loop swings for the shoulder (3 axes), elbow and wrist with the cross-entropy method.
A swing is either

  two:    two targets, A1 held for T seconds and then A2;
  knots:  --knots targets every --knot-dt seconds, linearly interpolated (a free wind-up and throw), optionally seeded from a
          policy's own action sequence (--seed-rollout file.npz --seed-target t, made by rollout.py).

and two searches: direct (the measured backswing, the hand's turn away from the throw before it, stays under
--direct-backswing degrees) and windup (unconstrained). --rollout replays recorded policy episodes open loop for calibration.

  uv run python probe.py --set azimuth_lo=45 --set azimuth_hi=55 --param knots --mode windup --tag right50
  uv run python probe.py --rollout rollouts.npz --only 23          # replay one recorded episode, with --set trace_steps=N
"""
import argparse, json, os, re, time
from pathlib import Path

import numpy as np
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel

HERE = Path(__file__).resolve().parent
SHIM = HERE.parent / "tools" / "train" / "player"
GROUPS = ["shoulder", "elbow", "wrist", "fingers"]
SWING = 6           # drives 0-5: shoulder x/y/z, elbow, wrist x/y
DT = 1 / 30         # one decision
HOLD = 0.2          # ThrowAgent.HoldSetupSteps / 240 Hz: the start pose is held while the hand closes, so a swing starts here
LINE = re.compile(r"\[probe\] arena (\d+) carry (\S+) high (\S+) speed (\S+) at (\S+) backswing (\S+) windup (\S+) fwd (\S+) "
                  r"share (\S+) speed (\S+) over (\S+) act (\S+)(?: drift (\S+))?(?: glitch (\S+))?")
POSE = re.compile(r"\[pose\] grip (\S+) (\S+) (\S+) palm (\S+) (\S+) (\S+)")


def vec(s): return [float(x) for x in s.split(",")]


def parse(text):
    rows = []
    for m in LINE.finditer(text):
        g = m.groups()
        rows.append({"carry": float(g[1]), "high": float(g[2]), "speed": float(g[3]), "at": float(g[4]),
                     "backswing": float(g[5]), "windup": float(g[6]), "fwd": float(g[7]),
                     "share": dict(zip(GROUPS, vec(g[8]))), "peak": dict(zip(GROUPS, vec(g[9]))),
                     "over": dict(zip(GROUPS, vec(g[10]))), "act": vec(g[11]), "drift": float(g[12] or -1), "glitch": int(g[13] or -1)})
    return rows


class Player:
    def __init__(self, a, extra):
        os.environ.setdefault("THROW_PLAYER", "/mnt/c/agentworld/rlhand/Builds/Throw/Throw.exe")
        os.environ["THROW_ARENAS"] = str(a.arenas)
        self.params, engine = EnvironmentParametersChannel(), EngineConfigurationChannel()
        self.log = HERE / "results" / f"probe_player_{a.port}.log"
        if self.log.exists(): self.log.unlink()
        self.env = UnityEnvironment(str(SHIM), base_port=a.port, side_channels=[self.params, engine], no_graphics=True,
                                    additional_args=["-logFile", str(self.log)], timeout_wait=120)
        engine.set_configuration_parameters(time_scale=50.0, target_frame_rate=-1, capture_frame_rate=0)
        for k, v in {"probe": 1, "probe_seconds": a.seconds, "arm_limits": 1, "eval_target": -2, "lesson": 5, "start_held": 1, "held_close": -1,
                     **extra}.items():
            self.params.set_float_parameter(k, float(v))
        # ThrowAgent.OnActionReceived maps a raw action to the drive target the agent logs: relative to the start pose (pose_<i>,
        # default DefaultPose) when pose_relative is on. Rows are matched to plans by that mapped final action.
        self.origin = np.zeros(SWING)
        self.origin[0] = -0.5
        for k, v in extra.items():
            if re.fullmatch(r"pose_\d+", k) and int(k[5:]) < SWING: self.origin[int(k[5:])] = v
        if extra.get("pose_relative", 0) < 0.5: self.origin[:] = 0
        self.env.reset()
        self.name = list(self.env.behavior_specs)[0]
        self.read = 0

    def text(self):
        t = self.log.read_text(errors="ignore") if self.log.exists() else ""
        return t

    def mapped(self, raw):
        a, s = np.clip(raw[:SWING], -1, 1), self.origin
        return np.where(s == 0, a, np.where(a >= 0, s + a * (1 - s), s + a * (1 + s)))

    def run(self, plans, rest):
        """plans: list of [n, 15] absolute action sequences, one row per decision (the last row holds on). Returns one result
        row per plan, matched by the plan's final swing action (the log can lag the episode end a little)."""
        todo = list(range(len(plans)))
        current, finished = {}, 0
        phase = getattr(self, "phase", {})          # decisions since each agent's episode began
        while finished < len(plans):
            dec, term = self.env.get_steps(self.name)
            for aid in term.agent_id:
                phase[aid] = 0
                if aid in current: current.pop(aid); finished += 1
            if len(dec) > 0:
                acts = np.tile(rest, (len(dec), 1)).astype(np.float32)
                for j, aid in enumerate(dec.agent_id):
                    ph = phase.get(aid, 0)
                    if aid not in current and ph == 0 and todo: current[aid] = todo.pop(0)
                    if aid in current:
                        p = plans[current[aid]]
                        acts[j] = p[min(ph, len(p) - 1)]
                    phase[aid] = ph + 1
                self.env.set_actions(self.name, ActionTuple(continuous=acts))
            self.env.step()
        self.phase = phase
        out = [None] * len(plans)
        for _ in range(20):
            rows = parse(self.text())[self.read:]
            used = set()
            for k, p in enumerate(plans):
                for n, r in enumerate(rows):
                    if n not in used and np.allclose(r["act"][:SWING], self.mapped(p[-1]), atol=2e-4):
                        out[k] = r; used.add(n); break
            if all(o is not None for o in out): break
            time.sleep(0.25)
        self.read += len(rows)
        return out

    def close(self):
        try: self.env.close()
        except Exception: pass


def two_plan(a, rest, x):
    """A1 for T seconds, then A2 (the fingers keep the rest pose)."""
    p = np.tile(rest, (int(a.seconds / DT) + 4, 1)).astype(np.float32)
    for k in range(len(p)): p[k, :SWING] = x[:SWING] if k * DT < x[SWING] else x[SWING + 1:]
    return p


def knot_plan(a, rest, x):
    """--knots targets (SWING values each) every --knot-dt seconds from the end of the hold, interpolated linearly, the last one held."""
    K = a.knots
    P = x.reshape(K, SWING)
    t = np.arange(int(a.seconds / DT) + 4) * DT
    p = np.tile(rest, (len(t), 1)).astype(np.float32)
    for j in range(SWING): p[:, j] = np.interp(t, HOLD + np.arange(K) * a.knot_dt, P[:, j])
    return p


def start(a, rest, seed):
    """(plan builder, clip, mean, sd) of the search."""
    if a.param == "two":
        mu = np.concatenate([rest[:SWING], [0.3], rest[:SWING]]).astype(float)
        sd = np.concatenate([np.full(SWING, 0.6), [0.25], np.full(SWING, 0.6)])
        return two_plan, mu, sd
    mu = np.tile(rest[:SWING], a.knots).astype(float)
    if seed is not None:       # the policy's own raw actions at the knot times
        t = (HOLD + np.arange(a.knots) * a.knot_dt) / DT
        mu = np.stack([np.interp(t, np.arange(len(seed)), seed[:, j]) for j in range(SWING)], 1).reshape(-1)
    return knot_plan, mu, np.full(len(mu), a.sd)


def cem(player, rest, direct, a, rng, seed=None):
    build, mu, sd = start(a, rest, seed)
    dim = len(mu)
    best = (-1e9, None, None)
    history = []
    for g in range(a.gens):
        X = mu + sd * rng.standard_normal((a.pop, dim))
        if g == 0 and direct:
            X[0] = mu  # the start pose held: carry from simply holding still
        if a.param == "two":
            X[:, :SWING] = np.clip(X[:, :SWING], -1, 1); X[:, SWING + 1:] = np.clip(X[:, SWING + 1:], -1, 1)
            X[:, SWING] = np.clip(X[:, SWING], 0.0, 1.2)
        else:
            X = np.clip(X, -1, 1)
        X = np.round(X, 4)
        plans = [build(a, rest, x) for x in X]
        rows = player.run(plans, rest)
        fit = []
        for x, r in zip(X, rows):
            if r is None: fit.append(-1e9); continue
            f = r["carry"]
            if direct: f -= 10 * max(0.0, r["backswing"] - a.direct_backswing)
            fit.append(f)
            if f > best[0]: best = (f, x.tolist(), r)
        fit = np.array(fit)
        elite = X[np.argsort(-fit)[:a.elite]]
        mu = 0.3 * mu + 0.7 * elite.mean(0)
        sd = np.maximum(0.7 * sd + 0.3 * elite.std(0), 0.03)
        b = best[2]
        history.append({"gen": g, "best": round(best[0], 2), "gen_best": round(float(fit.max()), 2),
                        "matched": int(sum(r is not None for r in rows))})
        print(f"  {'direct' if direct else 'windup'} gen {g:2d}  gen best {fit.max():6.2f}  best {best[0]:6.2f}  "
              f"(drift {b['drift']:.2f} carry {b['carry']:.1f} backswing {b['backswing']:.1f} speed {b['speed']:.1f})" if b else "", flush=True)
    return best, history


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pose", default="", help="i=v,... start pose in action units (pose_<i>)")
    ap.add_argument("--set", action="append", default=[], metavar="K=V", help="any other environment parameter")
    ap.add_argument("--arenas", type=int, default=16)
    ap.add_argument("--port", type=int, default=6300)
    ap.add_argument("--seconds", type=float, default=2.0, help="episode length, hold included")
    ap.add_argument("--gens", type=int, default=20)
    ap.add_argument("--pop", type=int, default=128)
    ap.add_argument("--elite", type=int, default=16)
    ap.add_argument("--direct-backswing", type=float, default=5.0)
    ap.add_argument("--mode", choices=["both", "direct", "windup"], default="windup")
    ap.add_argument("--pose-only", action="store_true")
    ap.add_argument("--rollout", help="npz from rollout.py: replay each recorded policy episode open loop and print its probe carry and speed next to its own")
    ap.add_argument("--only", type=int, help="with --rollout: replay just this episode, with --set trace_steps=N for a per-step [ptrace]")
    ap.add_argument("--param", choices=["two", "knots"], default="knots")
    ap.add_argument("--knots", type=int, default=12)
    ap.add_argument("--knot-dt", type=float, default=0.1)
    ap.add_argument("--sd", type=float, default=0.5, help="knots: initial spread of every knot")
    ap.add_argument("--seed-rollout", help="npz from rollout.py: start the knots search from one recorded episode (with --seed-target)")
    ap.add_argument("--seed-target", type=int, help="the held-out target index of the episode to seed from")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tag", default="")
    ap.add_argument("--out", default=str(HERE / "results" / "windup2" / "probe.jsonl"))
    a = ap.parse_args()

    extra = {}
    pose = {}
    for kv in filter(None, a.pose.split(",")):
        i, v = kv.split("="); pose[int(i)] = float(v); extra[f"pose_{int(i)}"] = float(v)
    for kv in a.set:
        k, v = kv.split("="); extra[k] = float(v)
    rest = np.array([0, 0, 0, 1, 0, 0] + [0] * 9, dtype=np.float32)   # raw actions that hold the start pose (elbow straight)
    for i, v in pose.items(): rest[i] = v

    player = Player(a, extra)
    player.seconds = a.seconds
    rng = np.random.default_rng(a.seed)
    t0 = time.time()
    try:
        if a.rollout:
            z = np.load(a.rollout, allow_pickle=True)
            eps = [k for k in z.files if k.startswith("raw")]
            if a.only is not None: eps = [eps[a.only]]
            plans = [z[k].astype(np.float32) for k in eps]
            res = player.run(plans, rest)
            if a.only is not None:
                print("\n".join(l for l in player.text().splitlines() if l.startswith("[ptrace]")))
            for k, r, row in zip(eps, res, z["rows"][[int(k[3:]) for k in eps]]):
                print(f"{k}: policy dist {row['dist']:.0f} thrown {row['thrown']:.1f} vrel {row['vrel']:.1f} | probe " +
                      (f"carry {r['carry']:.1f} speed {r['speed']:.1f} at {r['at']:.2f} drift {r['drift']} glitch {r['glitch']}" if r else "no result"))
            return 0
        hold = player.run([two_plan(a, rest, np.concatenate([rest[:SWING], [0.0], rest[:SWING]]))], rest)[0]
        m = POSE.search(player.text())
        where = {"grip": [float(x) for x in m.groups()[:3]], "palm": [float(x) for x in m.groups()[3:]]} if m else None
        print(f"start pose {pose or 'rest'}: {where}; holding still carries {hold and hold['carry']:.1f}")
        row = {"tag": a.tag, "pose": pose, "set": a.set, "where": where, "seconds": a.seconds,
               "hold_carry": hold and hold["carry"], "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
        seed = None
        if a.seed_rollout:
            z = np.load(a.seed_rollout, allow_pickle=True)
            idx = [i for i, r in enumerate(z["rows"]) if r["target"] == a.seed_target][0]
            seed = z[f"raw{idx}"][:, :SWING]
            print(f"seeded from episode {idx} (target {a.seed_target}): thrown {z['rows'][idx]['thrown']:.1f} vrel {z['rows'][idx]['vrel']:.1f}")
        if not a.pose_only:
            for mode in (["direct", "windup"] if a.mode == "both" else [a.mode]):
                (f, x, r), hist = cem(player, rest, mode == "direct", a, rng, seed)
                row[mode] = {"fitness": f, "plan": x, "result": r, "history": hist}
    finally:
        player.close()
    row["wall_seconds"] = round(time.time() - t0, 1)
    with open(a.out, "a") as fh: fh.write(json.dumps(row) + "\n")
    for mode in ("direct", "windup"):
        if mode in row and row[mode]["result"]:
            r = row[mode]["result"]
            print(f"{mode}: carry {r['carry']:.1f} (high target {r['high']:.1f}) speed {r['speed']:.1f} backswing {r['backswing']:.1f} "
                  f"drift {r['drift']} peak {r['peak']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
