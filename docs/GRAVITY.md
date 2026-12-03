# Real gravity

The PI, 2026-11-24: "rl arm we need realistic gravity", "we can anneal it to be harder over time".
Clark, on the site clips: "oh lets scale it down to real size too and real gravity".

## What "real" means here

The arm is 20.7 units long and the sim ran at 9.81 units/s², so for its size gravity was 1/27 of real: everything fell slowly, and the clips looked floaty.
A real arm about 0.75 m long under 9.81 m/s² moves exactly like this arm under 27 × 9.81 units/s², once each is played at its own speed (Froude similarity: lengths ×L, times ×√L).
`gravity_scale 27` with `froude 1` is that, in a scene still 20.7 units long (about 20 m, if a unit were a metre).

## Size

Clark: "oh lets scale it down to real size too and real gravity". `gravity_scale 27` alone was ruled not enough: the scene itself is real size.
`world_scale` (environment parameter, default 1) is the metres per arm unit; `real_size` runs at 1/27, so the arm is 20.7/27 = 0.77 m, the ball (radius 0.6 units) 2.2 cm, and `gravity_scale 1` is 9.81 m/s².
Before (top) and after (bottom) at 4 s of rl-learn, rl-01..03: `docs/media/real-size/sheet.jpg`; clips beside it.
`ThrowAgent.Build` makes the scene once, at the first episode (the parameter reaches the player with the first reset; a later change throws), scaling:

- the arm, built scaled under an inactive parent so its ArticulationBody anchors scale with it, and the ground, pedestal, ball, target and arena spacing;
- torques, drive gains and force limits by U² (U = world_scale; the masses are kept): lengths ×U, times ×1, speeds ×U, accelerations ×U, torques ×U²;
- PhysX's absolute tolerances: contact offset, bounce threshold, sleep threshold (by U²) and max depenetration speed, so a 1 cm finger is not inside a 1 cm tolerance (the `[arm]` line in the player log prints them).

Times do not change, so the 240 Hz physics step and the 30 Hz decisions stay as they were; with `froude 1` the speed caps follow the gravity in arm units, √(gravity_scale / U) = √27 in both scenes.
Everything the agent observes, is rewarded on and reports is divided back to arm units (`D` in `ThrowAgent.cs`): the held-out targets, the reach ramp, `gap`, throw distance and release speed are the same numbers at any `world_scale`, so a policy trained at one scale runs at the other and the tables below compare directly.

`froude 1` (`ThrowAgent.cs`) makes the arm keep pace with the stronger gravity, as a real arm's muscles do relative to its weight:

- speed caps, the servo gain and PhysX's `maxAngularVelocity` scale by √g;
- torque caps scale by g;
- observations of velocity are divided by √g, so the policy sees the same numbers for the same motion.

What stays in real time is the decision rate (30 Hz) and the action smoothing, so a throw at ×27 happens in 1/5.2 of the time with the same number of decisions per second: the timing gets harder, not the strength.

## Runs

| Run | From | Gravity | Steps |
|---|---|---|---|
| `gravity_real` | `far_elbow` | ×1.5 → ×27 over 8 lessons (×1.5 every 0.75M), real from 5.25M | 10M |
| `gravity_real2` | `gravity_real` | ×27 | 10M |
| `gravity_energy` | `gravity_real` | ×27, with `energy_cost 7` | 10M |
| `real_size` | `gravity_energy` | real size (`world_scale` 1/27) and 9.81 m/s², `energy_cost 7` | 10M (about 8.6 h of wall time, with queue pauses and one resume at 7.23M) |

`gravity_real` anneals gravity on a fixed schedule (`measure: progress`): it advances whether or not the policy has caught up.
Mean training reward fell from ~1.0 before the ramp to 0.18 at 6M and was back to 0.32 at 10M.

## Results

Held-out set (240 throws, 8 arenas, deterministic), at real gravity (`gravity_scale 27`, `froude 1`):

| Policy | Hits | 30 / 44 / 58 / 70 band | Mean throw distance (30 / 44 / 58 / 70) | Energy |
|---|---|---|---|---|
| `far_elbow` (no gravity training) | **0 / 240** | 0 / 0 / 0 / 0% | 21 / 15 / 16 / 13 | |
| `gravity_real` 10M | **49 / 240 (20%)** | 74 / 5 / 0 / 0% | 26 / 22 / 17 / 14 | 0.042 |
| `gravity_real2` 10M | **87 / 240 (36%)** | 79 / 52 / 12 / 0% | 26 / 36 / 21 / 14 | 0.047 |
| `gravity_energy` 10M | **72 / 240 (30%)** | 73 / 44 / 0 / 0% | 27 / 33 / 14 / 14 | 0.037 |
| `real_size` 10M (real-size scene) | **82 / 240 (34%)** | 68 / 60 / 8 / 0% | 26 / 36 / 20 / 14 | 0.036 |

At real size and real gravity the arm throws as well as before: 82 / 240 against 72 / 240, a difference inside the noise (one standard error is about 7 hits at p ≈ 0.32, n = 240).
`real_size` is evaluated in the real-size scene (`world_scale` 1/27, `gravity_scale 1`), with lengths in arm units.

`gravity_energy`, untrained for the new scene, on the same 240 throws at each `world_scale` (`gravity_scale` = 27 × `world_scale`, so gravity in arm units stays 27):

| `world_scale` | 1 | 0.5 | 0.2 | 1/27 (real size) |
|---|---|---|---|---|
| Hits | 75 / 240 | 78 / 240 | 72 / 240 | 56 / 240 |

The unchanged player scores 72 / 240 on that policy. The loss shows only at the smallest scale; the fine-tune (`real_size`) recovered it.

For scale, `far_elbow` at its own (1/27) gravity hits 63% of the same set (`docs/FAR.md`).
At real gravity `gravity_real` hit the near targets, but its throws carried 14–17 units against targets 58–70 out.
Ten more million steps at real gravity (`gravity_real2`) took the 44 band from 5% to 52% and began the 58 band (12%); the 70 band is still out of reach.

Energy is the arm's work per episode as a fraction of full power × seconds: |torque × joint speed| over each joint's torque cap × speed cap, averaged over shoulder, elbow and wrist (`Task/Energy`, `energy` in the eval row).
The PI, 2026-12-01: "penalize energy, the arm has too much power right now. and because of that it doesn't look natural".
`energy_cost` charges it as reward; `gravity_energy` sets 7, which costs 0.3 at `gravity_real`'s 0.042, and is otherwise `gravity_real2`.
It spends 22% less energy than `gravity_real2` (0.037 against 0.047), with release speed 50 against 54, and hits 72 against 87 of 240: the 30 and 44 bands nearly hold (73% and 44%), and the 58 band, which `gravity_real2` had begun (12%), is lost.
Side by side on the same 44-unit target (left `gravity_real2`, right `gravity_energy`): [energy.mp4](media/energy/energy.mp4), stills [sheet.jpg](media/energy/sheet.jpg).

## Curriculum

`gravity_real` raises gravity on a fixed schedule (`measure: progress` in `ml/config/gravity_real.yaml`): lesson k ends at progress 0.075 × k of the 10M steps, so ×1.5 holds to 0.75M, ×2.3 to 1.5M, ×3.4 to 2.25M, ×5 to 3.0M, ×7.6 to 3.75M, ×11.4 to 4.5M, ×17 to 5.25M, and ×27 (real) after.
[curriculum.mp4](media/curriculum/curriculum.mp4) (stills [sheet.jpg](media/curriculum/sheet.jpg)) shows the same held-out target thrown by the checkpoint at 1M, 2M, 3M, 4M and 5M steps, each at the gravity its lesson set (×2.3, ×3.4, ×5, ×11.4, ×17), and by the 10M-step policy at real gravity (×27): a tile's label is its checkpoint and gravity.
Made by `tools/train/grid.sh` (`--set gravity_scale=<lesson value>` per tile; `froude 1` comes from the run's configuration).

## Evaluating

`ml/eval.py` sets the run's own environment parameters (`results/<run>/configuration.yaml`, each curriculum's last lesson), so a gravity run is evaluated at ×27 with no flags; evaluate an older policy at real gravity with `--set froude=1 --set gravity_scale=27`, and in the real-size scene with `--set froude=1 --set gravity_scale=1 --set world_scale=0.037037037` (a `real_size` policy needs none).
Before that, the player got only eval's own parameters, and a policy trained with `pose_relative 1` never closed its hand (0 of 240 for both policies above).

```
uv run --project ml python ml/eval.py ml/results/gravity_real/Throw/Throw-10000042.onnx --episodes 240 --arenas 8
uv run --project ml python ml/eval.py ml/results/far_elbow/Throw/Throw-8000035.onnx --episodes 240 --arenas 8 --set froude=1 --set gravity_scale=27
```

Runs: `tools/train/train.sh gravity_real --init far_elbow --config gravity_real.yaml`, then `tools/train/train.sh gravity_real2 --init gravity_real --config gravity_real2.yaml` and `tools/train/train.sh gravity_energy --init gravity_real --config gravity_energy.yaml`.
Then `tools/train/train.sh real_size --init gravity_energy --config real_size.yaml` (real size).
