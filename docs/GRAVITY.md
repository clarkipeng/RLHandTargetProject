# Real gravity

The PI, 2026-11-24: "rl arm we need realistic gravity", "we can anneal it to be harder over time".
Clark, on the site clips: "oh lets scale it down to real size too and real gravity".

## Final flight

[Watch the 4K film](media/far/final-flight.mp4) · [Grip](media/far/final-grip.jpg) · [Flight](media/far/final-arc.jpg) · [Impact](media/far/final-impact.jpg)

The film follows five successful throws from `far_sectors` checkpoint `Throw-4000024.onnx`. The ball starts in the hand.
The first two shots follow the same throw, then the target moves farther out. The last throw travels toward the +50° target at 70 units.
The policy scored 149/240 on the held-out evaluation, including 10/56 at 70 units and 9/9 at that particular target.
The separate 60-second recording had 40 hits in 59 completed throws. All 40 recorded contacts passed the replay geometry check.

To reproduce the cut on Windows from WSL, build the current player with `tools/train/build.sh` and use the checkpoint and its training configuration in `ml/results/far_sectors`.
The [reel](../Assets/Showcase/Reels/final-flight.json) locks each camera and slows the recorded motion around release and impact.

```bash
out="$PWD/.context/final-flight"
mkdir -p "$out"
heavy --ram 2G -- uv run --frozen --project ml python ml/eval.py \
  ml/results/far_sectors/Throw/Throw-4000024.onnx --take "$out/sector.take" --seconds 60
heavy --ram 6G --vram 3G -- tools/win/unity.sh --graphics \
  -executeMethod Showcase.Editor.ReplayRenderer.RenderFromCommandLine \
  -take "$out/sector.take" -look Art -armMeters 0 -hit 0.5 \
  -reel "$PWD/Assets/Showcase/Reels/final-flight.json" \
  -out "$out/final-flight.mp4" -stills "$out/stills" -logFile "$out/render.log"
```

The render log should report five shots with `hit frozen`. The opening close-up cuts to the wide shot before release.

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

## Far targets (null result)

Clark: "hmm maybe make objective further so it can learn better throwing motions this is good for now though but keep working".
Goal: lift `real_size`'s far bands (58 and 70, 8% and 0% in the table above) by training toward farther targets.
Nothing here is in the code: the changes below were tried on a branch and did not move the far bands beyond the noise.

What training sampled in `real_size`: lesson 3 with `reach_start 70`, so half the targets 66-70 out and half anywhere 22-70 (62% of them 58 or more).
The distance ramp never moved off 70 (`Task/Reach` 70.0 and `Task/FrontierHit` 0.000 from 0 to 10M), and training throws carried 19.8 on average (`Task/ThrowDistance`); in the held-out eval the farthest throw was 54.
So the far targets were already most of training, and none was ever hit: the reward there was shaping only, `0.5 × e^(-gap/8)`, which is 0.001 for a throw 50 short.

Tried, each fine-tuned from the previous policy at real size (all `real_size` settings otherwise):

| Run | Change | Steps | Training result |
|---|---|---|---|
| `far_probe` | closeness reward scale 8 → 25 | 1M | hit 0.13, predicted gap 39.7, release speed 30: same as `real_size` at 10M |
| `far_probe2` | + `energy_cost` 7 → 2, `beta` 0.0002 → 0.001 | 1M | same; entropy -1.19 unchanged |
| `far_probe3` | + `windup_bonus` 0.5 (end 92, so never annealed) | 1M | wind-up bonus 0.094 → 0.127, hits and gap unchanged |
| `far` | the same, 10M planned | 3.19M, stopped | see below |
| `far_wide` | from `far` at 3M, `reach_start` 80: half the targets 76-80 out, the rest 22-80 (69% of them 58 or more) | 2M | wind-up bonus 0.20 → 0.22, hit 0.12, predicted gap 47, release speed 31, throw distance 19.8 |

Held-out set (240 throws, 8 arenas, deterministic, real-size scene), per band hits / throws:

| Policy | 30 | 44 | 58 | 70 | All |
|---|---|---|---|---|---|
| `real_size` 10M (re-evaluated here) | 40 / 63 | 33 / 57 | 4 / 60 | 0 / 60 | 77 / 240 |
| `far` 3M | 45 / 63 | 33 / 58 | 10 / 59 | 0 / 60 | 88 / 240 |
| `far_wide` 3M + 2M | 50 / 63 | 35 / 58 | 8 / 59 | 0 / 60 | 93 / 240 |

The band counts differ a little because the eval's seeded ball placement is not identical run to run; `real_size` scored 82 / 240 in the table above and 77 / 240 here on the same checkpoint.
One standard error is about 7 hits of 240, and about 5.5 points of hit rate on one band of 60.
The 58 band's 4 / 60 to 10 / 59 (`far`) and 8 / 59 (`far_wide`) is about 1.7 and 1.1 standard errors of the difference: inside the noise. The 70 band is 0 / 60 in all three, and its mean throw distance stays 14 (13.9, 14.0, 14.1).
The total, 77 to 88 and 93, is about 1 and 1.5 standard errors. The near bands did not drop.

What it suggests, not shown: the limit is the throwing motion the policy can find under training noise, not the reward or the sampled targets. Release speed in training (30) is well under the deterministic eval's (47-50), so the training noise degrades the very throws a far target needs, and a wider reward, a wind-up bonus and farther targets all left training at the same hit rate.
Tried next, and stopped at 1.0M steps: a gravity curriculum back up from low gravity with far targets (`far_elbow` reached 76-92 out at low gravity, `docs/FAR.md`).
`far_gravity` fine-tuned `far_wide` in the real-size scene (all `far_wide` settings, 80-92 out) with gravity in arm units g = `gravity_scale` / `world_scale` rising 1, 1.5, 2.3, 3.4, 5, 7.6, 11.4, 17, 27 (27 is real), a lesson ending when the smoothed mean reward held 0.95 (about 30% hits), `froude 1` throughout.
It never left the first lesson (g = 1, `gravity_scale` 0.037, tempo 1, the arm `far_elbow` trained on): over 0 to 1.0M steps mean reward was 0.055-0.077 (`far_wide` at real gravity: 0.74-0.78), `Task/Hit` 0.018-0.029 (0.12), `Task/FrontierHit` 0.000 and `Task/Reach` 80.0 throughout, training throw distance 38-40 (20), predicted gap 28-29 (47), policy entropy -1.24.
The run was stopped there, not run to its 3M: with reward at 0.07 against a 0.95 threshold no lesson could end, and no held-out eval of the trained policy was made.
Why it starts so low: `far_wide` was fit to real gravity, and on the same 240 held-out throws at lower gravity (`far_wide` 2.0M, real-size scene, `froude 1`, deterministic) it hits less, not more; its aim is calibrated to real gravity, and its far throws still carry 37-53 at the 58 and 70 bands:

| `gravity_scale` (g) | Hits, all | 30 / 44 / 58 / 70 band hit rate | Mean throw distance (30 / 44 / 58 / 70) |
|---|---|---|---|
| 0.037 (1) | 11 / 240 | 17 / 0 / 0 / 0% | 29 / 46 / 37 / 53 |
| 0.1 (2.7) | 26 / 240 | 28 / 13 / 0 / 0% | 30 / 45 / 41 / 48 |
| 0.25 (6.8) | 42 / 240 | 42 / 25 / 0 / 0% | 30 / 47 / 45 / 42 |
| 0.5 (13.5) | 103 / 240 | 62 / 76 / 31 / 0% | 29 / 42 / 37 / 18 |
| 1 (27, real; table above) | 93 / 240 | 79 / 60 / 14 / 0% | |

The 30 band has 65 throws and the 44 band 60; the 58 and 70 bands share the other 115 (about 58 each); one standard error is about 6 points of hit rate on a band.
Tried next: starting where `far_wide` still hits.
`far_g05` (`ml/config/far_g05.yaml`) fine-tuned `far_wide` for 3M more steps with all its settings, 80-92 out, and `gravity_scale` 0.5, 0.63, 0.79, then 1 (real), each lesson ending at a fixed share of the run (`measure: progress`, 0.25 / 0.5 / 0.75), so the last 0.75M steps are at real gravity.
Mean reward rose from 0.62 at 0.1M to 0.83 at 3M. On the same 240 held-out throws at real gravity (`Throw-3000024`, deterministic):

| Policy | 30 | 44 | 58 | 70 | All |
|---|---|---|---|---|---|
| `far_wide` 3M + 2M (table above) | 50 / 63 | 35 / 58 | 8 / 59 | 0 / 60 | 93 / 240 |
| `far_g05` (`far_wide` + 3M) | 48 / 64 | 37 / 58 | 16 / 59 | 0 / 59 | 101 / 240 |
| `far_ctrl` (`far_wide` + 3M at real gravity) | 53 / 64 | 39 / 58 | 16 / 58 | 0 / 60 | 108 / 240 |
| `far_noe` (`far_ctrl` + 3M, `energy_cost` 0) | 57 / 63 | 36 / 58 | 20 / 59 | 0 / 60 | 113 / 240 |
| `far_speed` (`far_ctrl` + 3M, `speed_bonus` 0.5 for `windup_bonus`) | 57 / 63 | 42 / 60 | 26 / 59 | 0 / 58 | 125 / 240 |
| `far_speed2` (`far_speed` + 3M, same settings) | 55 / 64 | 41 / 60 | 26 / 58 | 0 / 58 | 122 / 240 |
| `far_speed_x2` (`far_speed` + 3M, `speed_bonus` 1.0) | 55 / 64 | 42 / 60 | 26 / 58 | 0 / 58 | 123 / 240 |
| `far_reach60` (`far_speed` + 3M, `reach_start` 60) | 53 / 65 | 41 / 60 | 28 / 58 | 0 / 57 | 122 / 240 |
| `far_reach64` (`far_reach60` + 4M, `reach_start` 64.5) | 54 / 66 | 41 / 60 | 27 / 57 | 2 / 57 | 124 / 240 |
| `far_reach68` (`far_reach64` + 4M, `reach_start` 68.5) | 56 / 66 | 38 / 61 | 30 / 56 | 2 / 57 | 126 / 240 |
| `far_sectors` (`far_reach68` + 4M, 4 per-sector ramps from 40) | 59 / 66 | 43 / 61 | 37 / 57 | 10 / 56 | 149 / 240 |
| `far_sectors30` (`far_sectors` + 4M, sector ramps from 30) | 60 / 65 | 50 / 62 | 36 / 57 | 3 / 56 | 149 / 240 |
| `far_left` (`far_sectors` + 2M, trained only toward -60..-30) | 60 / 65 | 48 / 60 | 38 / 59 | 9 / 56 | 155 / 240 |
| `far_left2` (`far_left` + 2M, `reach_threshold` 0.15) | 59 / 65 | 51 / 62 | 36 / 58 | 5 / 55 | 151 / 240 |
| `far_left3` (`far_left2` + 2M, ramp from 46.5) | 58 / 65 | 43 / 62 | 22 / 58 | 9 / 55 | 132 / 240 |
| `far_demo` (`far_sectors` + 3M, behavioral cloning 0.5 for 1M steps on 6 demonstrated -50 swings) | 21 / 64 | 25 / 60 | 29 / 63 | 2 / 53 | 77 / 240 |
| `far_windup` (`far_sectors` + 2.5M, `windup_release` 0.5) | 59 / 64 | 48 / 62 | 37 / 58 | 8 / 56 | 152 / 240 |
| `far_left_windup` (`far_windup` + 2.5M, `windup_release` 1.0, trained only toward -60..-30) | 64 / 65 | 46 / 62 | 35 / 57 | 3 / 56 | 148 / 240 |
| `far_free` (`far_left_windup` with `energy_cost` 0 and `hold_shaping` 0) | 63 / 66 | 46 / 60 | 37 / 57 | 3 / 57 | 149 / 240 |
| `far_long` (`far_free` + 4.5M, same settings) | 52 / 65 | 48 / 61 | 23 / 58 | 9 / 56 | 132 / 240 |
| `far_aim` (`far_long` + 2.5M, full fan, aim reward) | 54 / 65 | 51 / 61 | 38 / 58 | 5 / 56 | 148 / 240 |
| `far_center` (same start and settings as `far_aim`, corrected hit score) | 58 / 65 | 55 / 62 | 34 / 56 | 2 / 57 | 149 / 240 |

The control, `far_ctrl` (`ml/config/far_ctrl.yaml`: every `far_g05` setting, `gravity_scale` 1 throughout, `Throw-3000013`), hits as much or more: 108 against 101, about 1 standard error the other way, and the same 16 in the 58 band.
So the gain over `far_wide` (93 to 101-108, the 58 band 8 to 16) came from the extra 3M steps, not from the gravity schedule; the schedule did not help. The 70 band is still 0, its mean throw distance 14-15.

Why the 70 band fails, per band in `far_ctrl`'s held-out eval (means over its 240 throws; release speed in arm units per second):

| Band | Release speed | Backswing (degrees) | Energy | Thrown |
|---|---|---|---|---|
| 30 | 55.4 | 23.1 | 0.037 | 25.9 |
| 44 | 69.8 | 42.1 | 0.049 | 36.6 |
| 58 | 45.2 | 38.4 | 0.041 | 27.4 |
| 70 | 30.1 | 55.1 | 0.022 | 14.3 |

At the 70 band the arm winds up furthest, then releases at under half its 44-band speed, with half the energy: a different, worse motion than the 44-band throw, which would land closer (closeness 0.26 against 0.10 at `gap_scale` 25).
Its shoulder's share of the release speed falls from 0.38 (44) to -0.07, and the wrist runs at its speed cap for 10.9 steps (0.8 at 44).
The fastest release in all 240 is 105 units/s (the longest throw 56.9); a 70 target needs about 115 (4.3 m/s), from 70 - 20 units of reach = v² / g at 45 degrees with g = 265 units/s².
`far_noe` (`ml/config/far_noe.yaml`) tested whether the energy charge holds the far throw back: without it the 70 band is unchanged (release speed 31.4, energy 0.026, thrown 14.6, 0 / 60), and 113 against 108 is inside the noise. The energy charge is not the limit.
`far_speed` (`ml/config/far_speed.yaml`) replaces the wind-up bonus with `speed_bonus` 0.5: at release, the ball's speed over the least speed that reaches the target from the release point, v² = g (dy + √(dy² + d²)), capped at 1 so every hit earns it whole.
It hits 125 against `far_ctrl`'s 108, about 2.4 standard errors of the difference, the first far-target change outside the noise; the 58 band goes 16 to 26 of 59, its release speed 45.2 to 61.0 and throw distance 27.4 to 37.1.
The 70 band is untouched: 0 / 58, release speed 31.6, backswing 59, thrown 14.5, the same slow motion. In training `Task/SpeedFraction` rose only 0.32 to 0.35 over the 3M steps.
`far_speed2` trains `far_speed` 3M steps more with the same settings: 122 against 125, no further gain; the 70 band stays 0 / 58 (release speed 30.9, thrown 13.8).
Across `far_ctrl`, `far_noe`, `far_speed` and `far_speed2`, the fastest release in each 240-throw eval is 105-108 units/s, short of the about 115 a 70 target needs, while the wrist runs at its speed cap.
`ml/probe.py` (docs/WINDUP.md, section 2), the open-loop search for the farthest throw, cannot answer whether 115 is reachable at real size: with `far_speed2`'s parameters it found a best carry of 32.3 (release speed 63, backswing 0, the ball drifting 14 in the hand, several generations with no valid throw), under the 56.9 the policy itself throws, and the same to the digit with `pose_relative` 0 or 1.
`far_speed_x2` (`ml/config/far_speed_x2.yaml`) doubles `speed_bonus` to 1.0 for the same 3M steps: 123 against `far_speed2`'s 122 and `far_speed`'s 125, no gain. The 70 band's release speed rises 30.9 to 38.8 and its throw distance 13.8 to 16.4, still 0 / 58.
`far_reach60` (`ml/config/far_reach60.yaml`) starts the distance ramp at 60 instead of 80: from 80 the ramp never moved and most training targets lay past the longest throw (57), where the reward is shaping only.
From 60 the frontier band (56-60) is partly hit, and over the 3M steps the ramp advanced on real hits to 63.0-64.5 in the 12 training players (frontier hit rate 0.31-0.38 against the 0.3 threshold).
Held out it hits 122 against `far_speed`'s 125, inside the noise, and the 70 band is still 0 / 57; but that band's throws changed: release speed 31.6 to 44.5, thrown 14.5 to 24.7, and 5 of its 57 throws carry 66 or more (71.0, 71.3, 76.2, 76.3, 80.9).
The fastest release is 113.2 units/s (105-108 in every earlier run), close to the about 115 a 70 target needs, so the arm's torque caps do allow throws past 70 at real size; what is missing is aiming them.
All five long throws went to one held-out target (index 23: 70 out, height +4, azimuth +50), the nearest passing 0.8 outside its edge (closest approach of ball to target surface); the other five 70-band targets get none.
[far_reach60-t23.mp4](media/far/far_reach60-t23.mp4) (stills [far_reach60-t23-sheet.jpg](media/far/far_reach60-t23-sheet.jpg)) records 16 s of throws at target 23 (`tools/train/clip.sh --target 23`); that recording, whose ball placement is not the eval's, holds 1 hit in its 13 throws, the first 70-band hit seen.
`far_reach64` (`ml/config/far_reach64.yaml`) continues the ramp from far_reach60's 63.0-64.5 for 4M steps; it ended at 68.6 in six players and 70.1 in one, the first run whose training targets reached the 70 band.
Held out it hits 124 (inside the noise of 122 and 125), and the 70 band scores for the first time, 2 / 57, both at target 23 (thrown 65.8 and 67.0, released at 116.1 and 115.7 units/s).
The 70 band's release speed goes 44.5 to 58.8 and its throw distance 24.7 to 40.4, with 22 of its 57 throws carrying 66 or more (5 in far_reach60); the fastest release is 116.1.
The long throw is one-sided: per 70-out target (azimuth) the mean throw distance is 14.1 (-50), 15.5 (-30), 14.4 (-10), 69.2 (+10), 75.0 (+30) and 76.5 (+50).
At +10 to +50 the arm throws far enough and the misses are aim; at -10 to -50 it still uses the old slow throw, so the far throw it has found works only toward one side.
[far_reach64-t22.mp4](media/far/far_reach64-t22.mp4) (stills [far_reach64-t22-sheet.jpg](media/far/far_reach64-t22-sheet.jpg)) records 16 s of throws at target 22 (+30): long throws, 0 hits in 13.
`far_reach68` (`ml/config/far_reach68.yaml`) trains `far_reach64` 4M steps more with the ramp from 68.5; it ended at 70.0-71.5, so the 70 band was inside training throughout.
Held out: 126 (inside the noise of 124), the 70 band 2 / 57 again (one each at +30 and +50), fastest release 112.4.
The one-sided throw did not change: mean throw distance per 70-out target 14.1 (-50), 16.1 (-30), 13.9 (-10), 70.4 (+10), 75.2 (+30), 77.0 (+50). Training at 70 for 4M steps did not teach the -10 to -50 side the long throw.
[far_reach68-t18.mp4](media/far/far_reach68-t18.mp4) (stills [far_reach68-t18-sheet.jpg](media/far/far_reach68-t18-sheet.jpg)) records 16 s of throws at target 18 (-50, 70 out): short lobs, 0 hits in 18.

`far_sectors` (`ml/config/far_sectors.yaml`) splits the distance ramp by direction: `reach_sectors` 4 gives each 30-degree azimuth sector its own reach and its own 64-throw window, so one side's hits no longer push the other side's targets out.
It trains `far_reach68` 4M steps more with every sector starting at 40.
The sectors ended at 40.3 (-60..-30), 57.7 (-30..0), 71.2 (0..30) and 76.2 (30..60).
Held out: 149 (from 126, about 3 standard errors), and the 70 band 10 / 56 (from 2), 9 of them at +50 (9 / 9).
-10 at 58 out now hits 7 / 8 (from 2 / 8).
The -60..-30 sector never left 40: -50 still misses from 44 out, though its throws there carry 35.9 (from 29.1).
[far_sectors-t23.mp4](media/far/far_sectors-t23.mp4) (stills [far_sectors-t23-sheet.jpg](media/far/far_sectors-t23-sheet.jpg)) records 16 s of throws at target 23 (+50, 70 out): 16 hits in 17.
The [slow-motion flight](media/far/far_sectors-flight.mp4) shows one hit from a separate recording at the same target. The player recorded 19 hits in 20 completed throws. The held-out evaluation scored 9/9 there and 10/56 across the whole 70 band.

`far_sectors30` (`ml/config/far_sectors30.yaml`) trains `far_sectors` 4M steps more with every sector's ramp from 30, so the -60..-30 sector, stuck at 40, gets frontier targets it hits.
It is a null result on that sector: it climbed from 30 to 40.2 and stopped where `far_sectors`' did, and -50 still misses from 44 out (throws carry 35.5).
The total is unchanged (149) but moves: the 44 band gains 7 (-30 at 44 out 9 / 10, from 3 / 9), the 70 band loses 7 (+50 3 / 9, from 9 / 9), since the + sectors climbed back only to 63.8 and 64.8 in 4M steps.
The -50 throws are not held back by a joint limit: in the clips, the shoulder of a +50 throw at 70 out sweeps to within 5 degrees of its stops (x and y to -90, z to -96), while at -50 it stays between -67 and 27 on every axis and never comes near one; the policy has not found the large shoulder swing toward that side.
[far_sectors30-t6.mp4](media/far/far_sectors30-t6.mp4) (stills [far_sectors30-t6-sheet.jpg](media/far/far_sectors30-t6-sheet.jpg)) records 16 s of throws at target 6 (-50, 44 out): short, 0 hits in 18.
`far_left` (`ml/config/far_left.yaml`) asks whether practice alone moves -50: it trains `far_sectors` 2M steps more on the -60..-30 fan only (`azimuth_lo` -60, `azimuth_hi` -30; the held-out targets are unchanged).
Its sector's ramp crept from 40 to 42.7 (frontier hit rate 0.17 against the 0.3 threshold). Held out: 155 (inside the noise of 149).
-30 at 44 out goes to 10 / 10 (3 / 10 in `far_sectors`), but -50 at 44 out is still 0 / 9 (throws carry 37.1, from 35.9).
Past the ramp the - side's throws shrink rather than grow: -50 carries 15.2 at 58 out and 15.7 at 70, under its 37.1 at 44, the slow lob of a target distance never trained on that side.
[far_left-t7.mp4](media/far/far_left-t7.mp4) (stills [far_left-t7-sheet.jpg](media/far/far_left-t7-sheet.jpg)) records 16 s of throws at target 7 (-30, 44 out): 14 hits in 20.
Per target, `far_sectors` / `far_left` (hits / throws, mean carry):

| Band | -50 | -30 | -10 | +10 | +30 | +50 |
|---|---|---|---|---|---|---|
| 44 | 0/9 35.9 · 0/9 37.1 | 3/10 43.4 · 10/10 41.4 | 10/11 · 11/11 | 11/12 · 11/11 | 9/11 · 10/11 | 10/11 · 8/11 |
| 58 | 0/11 15.2 · 0/11 15.2 | 0/10 32.8 · 0/10 30.5 | 8/9 · 9/9 | 9/9 · 9/10 | 11/11 · 10/11 | 11/11 · 11/11 |
| 70 | 0/10 13.8 · 0/11 15.7 | 0/11 16.1 · 0/11 20.8 | 0/10 28.0 · 0/11 13.7 | 0/10 · 0/10 | 1/9 · 3/9 | 9/9 · 6/9 |

`far_left2` (`ml/config/far_left2.yaml`) trains `far_left` 2M steps more with `reach_threshold` 0.15, so that sector's ramp moves on fewer hits: it went 40 to 47.4, but its frontier hit rate fell to 0.05 and the mean training throw stayed at 29.
Held out: 151 (noise). -50 at 44 out is still 0 / 9, though its carry keeps rising slowly, 35.9 (`far_sectors`), 37.1 (`far_left`), 39.9; the 70 band falls to 5 (+50 4 / 9), the right side being untrained for 4M steps.
`far_left3` (`ml/config/far_left3.yaml`) trains `far_left2` 2M steps more with that ramp from 46.5: the ramp never moved (47.2 throughout, frontier hit rate 0.03-0.08) and -50 at 44 out carries 39.3, so -50's carry has levelled off at about 40 (35.9, 37.1, 39.9, 39.3).
Held out it falls to 132 (about 2.7 standard errors under 151): after 6M steps on the left only, the + side overshoots (+10 at 58 out carries 61.0, 1 / 10).
Practice toward -50 alone has reached its limit; the next change has to be to what the arm is asked or shown, not how long it trains.
Is a long throw toward -50 possible at all? The old probe could not say, for two reasons that are now fixed.
Its "drift 8-15" was a wrong measurement (it tracked the rotating upper arm, not the fixed root; the root never moves), and it swung a mass added to the palm instead of the real ball held in the closed hand.
`ml/probe.py` now swings the real held ball in the same environment as the policy (`start_held`), searches 40 knots per joint (one per decision), and can start from a policy's recorded episode (`ml/rollout.py`).
Check: replaying `far_sectors`' own actions open loop gives the probe's carry at y=-12 next to the policy's thrown figure (+50 at 70 out: policy 65.6 at 116 units/s, probe 77.0 at 114; +30: 76.7 and 67.9; 58 out: 55 and 55-59), and a seeded search toward +45..+55 reaches 78.0 at 115.9 units/s, so the probe passes the +50 check (the old "77" for +50 was really +30; +50 at 70 is thrown at about 66).
Toward -55..-45 the best open-loop swing carries 51.5 at 76 units/s (seeded from the -50 policy episode at 44 out; 70 generations, still creeping at 44.8 after 30) and 51.3 at 104 units/s (seeded at 58 out), 36.5 unseeded; toward -35..-25 it carries 51.5 at 78.5 (unseeded 33.7). The same measure is 78 toward +50.
So -50 at 44 out is within reach of the arm as it is (the probe's 51 is about 44 as the policy's thrown figure, which the trained policies leave at 36-40) while -50 at 58 out was not found: the arm points along -50 at rest, so the throw needs a wind-up, and the search found no swing past about 51. This is a search result, not a proof of a hard limit, and the seeds come from policies that fail toward -50.
`far_demo` (`ml/config/far_demo.yaml`) teaches the -50 wind-up by imitation, and fails.
`ml/demo.py` plays the probe's `m50s` swing (40 knots, `ml/demo_plans.json`) in the real training environment with a finger release, and records it with a `DemonstrationRecorder` (`-demoDir`; `demo_az/dist/y` move the target).
Of the three -50 swings only `m50s` repeats: `l50s6` threw 52 once and 18 on the rerun, `l50s12` 11-36 depending on release time, while `m50s` throws 44-47 at every release within 2 decisions (open-loop it carries 44.8 in the probe, 47 as thrown).
Six demos were kept, all of that swing at 44 out, height -5, azimuths -54, -56 and -58 (outside the held-out -50 band): 5 hit, the sixth misses by 0.01 (thrown 39.4-41.6 at the hit; vrel 61-68, backswing 24).
`far_sectors` + 3M steps with `behavioral_cloning` strength 0.5 for the first 1M: 77 / 240 held out (149 for `far_sectors`, 155 for `far_left`; one standard error about 7), per band 21 / 64, 25 / 60, 29 / 63, 2 / 53.
-50: 0 / 38 (thrown 16.6, backswing 28.0, vrel 35.9; `far_sectors` 9 / 40, 22.6, 12.1, 33.7), and at 44 out 0 / 8 with thrown 21.1 (35.9 before). -30: 0 / 42, thrown 19.5 (`far_sectors` 14 / 40, 29.6).
So six near-identical demonstrations at strength 0.5 did not teach a wind-up; they pulled the whole policy off its throws (the 30 band fell from 59 to 21), the -50 carry fell, and no -50 throw hit.
A gentler version (strength 0.1, or GAIL) with demos at several azimuths and distances is untried; the swing found is one motion and the target observation barely tells the policy when to use it.
Training noise is small: `Policy/Entropy` -1.25 per action is a sigma of 0.07 on actions in [-1, 1], flat through `far_wide` and `far_ctrl`.

`far_windup` (`ml/config/far_windup.yaml`, `windup_release` in ThrowAgent.cs) pays for the wind-up the rest pose lacks. The hand rests pointing at -45 degrees, so a throw to +50 sweeps 95 degrees from rest (vrel 97 at 44 out, backswing 34) while -50 has none (backswing 14, vrel 48). At each release the agent adds `windup_release x lacking x min(backswing/40, 1) x carried`, with `lacking = max(0, 1 - |azimuth + 45| / 95)` (0.95 at -50, 0.84 at -30, 0.42 at +10, 0 at +50), and `carried = clamp((release speed / least speed that reaches the target - 0.5) / 0.5)`, so nothing is paid without a throw that nearly reaches. Weight 0.5, default 0; no torque cap or joint limit changed. `far_sectors` + 2.5M steps.
Held out: 152 / 240 (149 for `far_sectors`, 155 for `far_left`; one SE is 7), bands 30/44/58/70 59/64, 48/62, 37/58, 8/56. The term works on what it pays for: -50 backswing 12 to 27 degrees, vrel 34 to 38, carry 22.6 to 26.4; -30 backswing 25 to 41, vrel 45 to 53, carry 29.6 to 36.4. Hits barely follow: -50 10 / 40 (9), -30 19 / 40 (14), and -50 at 44 out is still 0 / 9 (carry 40.0 from 35.9, vrel 52, backswing 61 against 20), so a larger backswing alone does not reach 44. Gains are inside the noise, a null for the -50 hits; the clip [far_windup-t6.mp4](media/far/far_windup-t6.mp4) (stills [far_windup-t6-sheet.jpg](media/far/far_windup-t6-sheet.jpg)) records 16 s at target 6 (-50, 30 out).

`far_free` asks whether the arm winds up less because keeping still is the safe choice while the ball is held (`ml/config/far_left_windup.yaml`, `ml/config/far_free.yaml`; `hold_shaping` in ThrowAgent.cs, default 1, 0 makes `Potential()` zero in a held start, so its step terms and the two terminal terms that hand it back are zero). Both runs start from `far_windup`, train 2.5M steps on the -60..-30 fan only (`azimuth_lo` -60, `azimuth_hi` -30) with `windup_release` 1.0 (twice `far_windup`'s); `far_free` also sets `energy_cost` 0 and `hold_shaping` 0. Torque caps, joint limits and the rest pose are unchanged, and action 0 still holds the rest pose (`pose_relative`).
Size of the stillness terms, per episode, from the 240 held-out throws of `far_windup` (every episode throws; the eval log now prints `energy`, `shaping`, the net reward from `Potential()`, and `drop`): `energy_cost` 2.0 x energy is -0.057 toward -50, -0.085 toward -30, -0.128 toward +30 and -0.136 toward +50, so the wind-up the left side lacks is not what it charges for; the arm charges the long right-hand swings more. The shaping potential pays +0.138 toward -50, +0.132 toward -30, +0.147 toward +30 and +0.139 toward +50 net: the same for every azimuth, because the steps sum to the potential when it freezes minus the potential at the start, so a wind-up that lowers the ball and raises it again before release costs nothing, and only the value at the throw counts. Against these a hit pays 1 + 0.5 + up to 0.25, and `windup_release` 0.5 at most 0.48 toward -50 (0.95 lacking x backswing/40 x carried). `drop` (the potential's peak minus its frozen value) is 0.30 in every episode: the frozen value is read after the ball leaves the hand, so it measures the release, not the wind-up. Not measured: the lowest the potential goes during a wind-up. Other stillness terms: `action_rate_cost` 1e-4 x the summed squared change of the drive targets (tiny), and the terminal -potential for holding the ball to the end of the episode (a throw always beats it).
Held out, one SE about 7: `far_left_windup` 148 / 240 and `far_free` 149 / 240 (`far_windup` 152, `far_left` 155, `far_sectors` 149), so removing the two terms changed nothing the noise would not. Bands 30/44/58/70 are in the table; the 70 band falls from 8 to 3 as the right side goes untrained. -50 and -30, hits / throws and mean thrown distance, release speed (vrel), backswing in degrees (`far_windup` / `far_left_windup` / `far_free`):
| Target | hits | thrown | vrel | backswing |
|---|---|---|---|---|
| -50, all distances | 10/40 / 11/40 / 11/41 | 26.4 / 26.9 / 26.7 | 38 / 41 / 41 | 27 / 32 / 28 |
| -30, all distances | 19/40 / 18/40 / 17/41 | 36.4 / 33.9 / 31.1 | 53 / 48 / 43 | 41 / 34 / 28 |
| -50 at 44 out | 0/9 / 0/9 / 0/9 | 40.0 / 42.2 / 42.7 | 52 / 57 / 57 | 61 / 64 / 61 |
| -30 at 44 out | 9/10 / 7/9 / 8/9 | 42.6 / 43.9 / 44.2 | 68 / 69 / 70 | 56 / 61 / 61 |
A null result: -50 at 44 out is still 0 / 9 in all three, carry rising only from 40.0 to 42.2 and 42.7 (44 is the target), and the doubled `windup_release` raised the -50 backswing only from 27 to 32 degrees (and the -30 backswing and speed fell, 41 to 34 and 53 to 48, against `far_windup`). Removing the energy cost and the held-start shaping did not bring the wind-up back (-50 28, -30 28 degrees against 32 and 34 with them), so these two terms are not what holds -50 at 40. The player copy that trained both runs predates the `drop` log line; the numbers for `far_windup` above come from a re-evaluation of it with the new line (152 / 240 again). Clip [far_free-t6.mp4](media/far/far_free-t6.mp4) (stills [far_free-t6-sheet.jpg](media/far/far_free-t6-sheet.jpg)): 16 s at target 6 (-50, 44 out) of `far_free`.

`far_long` (`ml/config/far_long.yaml`) trains `far_free` 4.5M steps more with the same settings (left fan -60..-30, `windup_release` 1.0, `energy_cost` 0, `hold_shaping` 0); 4.5M is what 1h45m allowed at the 730 steps/s measured for `far_left_windup`. The trainer gave up its place once to another job and resumed from its checkpoint at 1.43M.
Held out: 132 / 240 (`far_free` 149, `far_left` 155; one SE is 7), bands 30/44/58/70 52/65, 48/61, 23/58, 9/56. The left side moved and the rest fell: -50 hits 16 / 40 (`far_free` 11 / 41), -30 20 / 40 (17 / 41), but the 30 band fell from 63 to 52 and the 58 band from 37 to 23 as 4.5M steps on the left fan only drifted the rest. -50 at 44 out hits for the first time, 6 / 9 (0 / 9 in `far_windup`, `far_left_windup` and `far_free`), carry 39.8, vrel 59 (57), backswing 66 degrees (61); -30 at 44 out 9 / 9. -50 overall: thrown 28.0, vrel 43.8, backswing 48.1 (`far_free` 26.7, 41, 28); -30: thrown 32.4, vrel 48.3, backswing 31.4 (31.1, 43, 28). So longer left-only practice with those settings gets -50 at 44 out, at the cost of the total, which is 17 below `far_free`; -50 at 58 and 70 out are 0 / 10 each, and so are -30 at 58 and 70. Clip [far_long-t6.mp4](media/far/far_long-t6.mp4) (stills [far_long-t6-sheet.jpg](media/far/far_long-t6-sheet.jpg)): 16 s at target 6 (-50, 44 out).

`far_aim` (`ml/config/far_aim.yaml`) asks whether paying for accuracy, not closeness, gives a more accurate throw. Three settings in ThrowAgent.cs, each 0 (off) by default. `aim_s` replaces both gap terms, the one at release and the terminal one, with 0.5·exp(-(miss / (`aim_s`·target radius))²), where miss is the predicted centre-to-centre distance at release: with `aim_s` 2 and radius 4, a miss of 8 from the centre pays 37% (the old exp(-gap/25) paid 82% for a gap of 5 and 67% for 10). `hit_center` adds up to that much on a hit, the more the closer the ball lands to the centre. `action_noise` adds Gaussian noise of that size to every action in training (not in eval), so a swing has to land despite small errors. `far_aim` trains `far_long` 2.5M steps on the full fan with `aim_s` 2, `hit_center` 0.5, `action_noise` 0.05 and `elbow_bonus` 0, and keeps `speed_bonus`, since the narrow aim term pays almost nothing for a short throw at 70 out. It gave up its place twice to a timed run and resumed from its checkpoint at 384k.
Held out: 148 / 240 (`far_long` 132, `far_free` 149, `far_left` 155; one SE is 7), bands 54/65, 51/61, 38/58, 5/56. Mean closest-approach miss (0 on a hit), `far_aim` against `far_long`: 0.0 / 0.4 at 30 out, 0.1 / 0.2 at 44, 8.6 / 8.0 at 58, 23.0 / 23.7 at 70. A null result: it gains back what `far_long` lost on the right, as full-fan training alone would be expected to, and ties `far_free`; the misses that remain are throws that fall short at 58 and 70 out, which a tighter aim term does not fix. -50 at 44 out falls from 6 / 9 to 3 / 9 (miss 0.9, carry 41.7); -50 overall 12 / 40, backswing 58 degrees (`far_long` 48); -30 17 / 42, thrown 37.6, vrel 55 (32.4, 48). No clip: it does not beat `far_left`.

## Scoring the path of a hit

A direct hit and a graze both end on the first physics step at which the ball overlaps the target. The original `hit_center` score in `far_aim` measured the overlap depth divided by the sum of the radii. At exact first contact that score is zero for both throws. The reward mostly reflected how far the ball moved into the target in one physics step.

`far_center` measures the perpendicular distance from the target centre to the ball's line of flight at that step. The score falls linearly from 1 for a direct hit to 0 for a tangent, using the combined radius of the target and ball. A stationary ball earns no bonus. This local approximation uses the direction of travel at contact.

Replaying `far_aim` with the new player reproduced all 240 logged throws, including the same 148 hits. Across those hits the original score averaged approximately 0.035 (from the rounded gaps divided by 4.6 arm units) and the new score averaged 0.548. At a weight of 0.5 the average bonus on the same hits changes from about 0.018 to 0.274. That comparison measures the change to the reward alone.

The player records `Task/HitCentred` even when the bonus is disabled. `ml/eval.py` uses actual hit events for the totals and the distance and target breakdowns. Each `hit_centred` mean includes only hits. A group without hits or with missing scores has no mean. A recorded take counts only completed episodes inside the recording.

### More hits nearby, fewer farther out

[![Held-out hits and throws by direction and distance for each policy](media/far/far_center.png)](media/far/far_center.png)

The top pair compares the shared ramp with four independent ramps. The bottom pair compares two full-fan runs from `far_long` using the same `far_aim.yaml`, arm strength, joint limits and 2.5M-step budget. All four evaluations used the same rebuilt player, deterministic actions, a held start and eight arenas. All 720 previously logged throws matched on every field the earlier players reported. The mean scores on the chart all use the incoming path.

`far_center` hit 149/240 against 148/240 for `far_aim`. Mean score on hits rose from 0.548 to 0.578. At 30 and 44 units combined the count rose from 105/126 to 113/127, but at 58 and 70 units it fell from 43/114 to 36/113. At 70 units the mean release speed fell from 77.7 to 69.0 arm units/s, mean carry from 49.4 to 44.3 units and mean backswing from 43° to 35°. The two hits there averaged 0.070, both near the rim. These are single training runs with repeated targets. One extra hit overall offers little evidence of better accuracy.

Keep `far_sectors` for distance. It hit 10/56 at 70 units, up from 2/57 for `far_reach68`, with mean release speed rising from 59.6 to 72.3 arm units/s. Nine of those ten hits came at +50°. Neither the sector ramp nor the new reward produced a hit to the left of centre at 70 units.

The [far_center throw at −30° and 44 units](media/far/far_center-t7.mp4) shows a 62° backswing. This target scored 10/10 in evaluation. The separate recording scored 24/24 completed throws there. Both slow-motion clips show a single throw from a locked camera.

To repeat the corrected run on the gaming PC with the local `far_long` checkpoint, use `WIN_ROOT=/mnt/c/agentworld/rlhand_aim tools/train/train.sh far_center --build --init far_long --config far_aim.yaml` in a fresh run directory. The measured run resumed from checkpoints after five queue yields and a worker timeout at step 107,939. The final export was `ml/results/far_center/Throw/Throw-2500019.onnx`. Some workers required forced shutdown after the export. The exported file completed the full evaluation and recording.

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
