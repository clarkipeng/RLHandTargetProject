# Real gravity

The PI, 2026-11-24: "rl arm we need realistic gravity", "we can anneal it to be harder over time".
Clark, on the site clips: "oh lets scale it down to real size too and real gravity".

## What "real" means here

The arm is 20.7 units long and the sim ran at 9.81 units/s², so for its size gravity was 1/27 of real: everything fell slowly, and the clips looked floaty.
A real arm about 0.75 m long under 9.81 m/s² moves exactly like this arm under 27 × 9.81 units/s², once each is played at its own speed (Froude similarity: lengths ×L, times ×√L).
So `gravity_scale 27` is real gravity for a human-sized arm, and shrinking the scene to metres instead would change nothing on screen; it would only move PhysX's fixed tolerances (contact offset, sleep thresholds) against a ~1 cm finger.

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

`gravity_real` anneals gravity on a fixed schedule (`measure: progress`): it advances whether or not the policy has caught up.
Mean training reward fell from ~1.0 before the ramp to 0.18 at 6M and was back to 0.32 at 10M.

## Results

Held-out set (240 throws, 8 arenas, deterministic), at real gravity (`gravity_scale 27`, `froude 1`):

| Policy | Hits | 30 / 44 / 58 / 70 band | Mean throw distance (30 / 44 / 58 / 70) |
|---|---|---|---|
| `far_elbow` (no gravity training) | **0 / 240** | 0 / 0 / 0 / 0% | 21 / 15 / 16 / 13 |
| `gravity_real` 10M | **49 / 240 (20%)** | 74 / 5 / 0 / 0% | 26 / 22 / 17 / 14 |
| `gravity_real2` | pending | | |

For scale, `far_elbow` at its own (1/27) gravity hits 63% of the same set (`docs/FAR.md`).
At real gravity the near targets are hit, but throws carry 14–17 units against targets 58–70 out: the policy has not yet relearned a throw with the power and timing the far bands need.

## Evaluating

`ml/eval.py` sets the run's own environment parameters (`results/<run>/configuration.yaml`, each curriculum's last lesson), so a gravity run is evaluated at ×27 with no flags; evaluate an older policy at real gravity with `--set froude=1 --set gravity_scale=27`.
Before that, the player got only eval's own parameters, and a policy trained with `pose_relative 1` never closed its hand (0 of 240 for both policies above).

```
uv run --project ml python ml/eval.py ml/results/gravity_real/Throw/Throw-10000042.onnx --episodes 240 --arenas 8
uv run --project ml python ml/eval.py ml/results/far_elbow/Throw/Throw-8000035.onnx --episodes 240 --arenas 8 --set froude=1 --set gravity_scale=27
```

Runs: `tools/train/train.sh gravity_real --init far_elbow --gpu --config gravity_real.yaml`, then `tools/train/train.sh gravity_real2 --init gravity_real --gpu --config gravity_real2.yaml`.
