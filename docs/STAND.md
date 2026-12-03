# Starting the ball on the pedestal

Result: not learned. No policy trained here picked the ball up (lift 0 in every probe window), so stand mode is not shipped.
What ships is one fix the work found: the fingers' origin is the closed grip in every start.

## What was tried

The ball starts on the pedestal and the policy must reach, grasp, lift and throw. Initialized from `gravity_energy` (72/240 held-out hits, energy 0.037), then `real_size`.
A curriculum lowered the share of held starts (`start_held` 0.7, 0.5, 0.3, 0.15, then 0), each lesson advancing on measured reward.

## Numbers

Windows are 100k training steps.

| probe | steps | finger mapping | stand grasp | stand lift | stand hit | lessons advanced |
|---|---|---|---|---|---|---|
| v1, v2 | 2M each | stand-only origin (open hand) | about 0.4% per window | 0 | 0 | 0 |
| v3 | 3M (30 windows) | closed-grip origin, first `stand_bonus` | 1.4% to 6.1% per window | 0/30 windows | 0/30 | 0 (stuck in `held70`) |
| v4 | 3M (30 windows) | closed-grip origin, ratchet bonus | above 0 in 2/30 windows, at most 1.1% | 0/30 windows | 0/30 | 0 (stuck in `held70`) |

Untrained `gravity_energy` at `start_held` 0, 240 episodes: grasp 11/240 (4.6%), lift 0/240, hit 0/240.
With the old stand-only origin the same policy grasped 0.4% (probe windows above).

## The finding that ships

Held starts closed the fingers from a closed-grip origin, stand starts from an open hand, so one action meant two things and a held-start policy opened its hand on the pedestal.
One mapping for every start took the untrained grasp rate from 0.4% to 4.6%.
This changes `ThrowAgent.cs` for every run with `pose_relative 1` that starts without a held ball.

## What the last probe did and did not test

v4 was meant to test a lift-targeted change (a ratchet bonus for the ball's best height while grasped, plus a `Task/Stand/Rise` stat).
It is inconclusive: the ratchet never ran.
`train.sh` runs a per-run copy of the player (`Builds/runs/<run>`) and refreshes it only with `--build`.
`build.sh` was run alone, so v4 ran the copy left by v3 (built 01:41, before the ratchet; its `Assembly-CSharp.dll` lacks `Task/Stand/Rise`), which is why `Rise` never logged.
So v4 repeated v3 on the closed-grip mapping, and "does a ratchet turn grasps into lifts" is untested.
Why grasp fell from v3 to v4 is not known.

## Not answered

Whether a grasp slips or the ball is never raised: `Rise` was never logged.
Next try: build the player through `train.sh --build` (or delete the run copy first), then check `Task/Stand/Rise` in the first window to confirm the ratchet is live.
