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
| v5 | 5.05M (50 windows, cut by a machine restart; lift already 0/15 at 1.5M) | closed-grip origin, ratchet bonus, run on a fresh player, real size, from `real_size` | above 0 in 14/50 windows, at most 1.4% | 0/50 windows | 0/50 | 1 (`held70` to `held50` at 3.1M) |

Untrained `gravity_energy` at `start_held` 0, 240 episodes: grasp 11/240 (4.6%), lift 0/240, hit 0/240.
With the old stand-only origin the same policy grasped 0.4% (probe windows above).

## The finding that ships

Held starts closed the fingers from a closed-grip origin, stand starts from an open hand, so one action meant two things and a held-start policy opened its hand on the pedestal.
One mapping for every start took the untrained grasp rate from 0.4% to 4.6%.
This changes `ThrowAgent.cs` for every run with `pose_relative 1` that starts without a held ball.

## What v4 and v5 tested

v4 was meant to test a lift-targeted change (a ratchet bonus for the ball's best height while grasped, plus a `Task/Stand/Rise` stat), but it ran a stale player copy (built before the ratchet, no `Rise` stat), so it repeated v3.
v5 is the real test: run `stand_ratchet`, a new run id, built with `train.sh --build` (fresh copy of the player, real size, `--init real_size`, start_held share 0.7 and the lessons above).
`Task/Stand/Rise` logged in all 50 windows, and was above 0 in 7 of them (at most 0.0001 arm units: the ball's best rise while grasped, against the lift's 2), so the ratchet was live and almost never paid.
Result: lift 0 in 50/50 windows (0/15 at the 1.5M check), hit 0/50, grasp above 0 in 14/50 windows (at most 1.4%, 0 in every window after 2.0M).
The share lesson did advance once (`held70` to `held50` at 3.1M), on the held starts' reward.
The machine restarted at 5.05M and the run was not resumed: the 1.5M criterion (lift above 0 in some window) had failed and 3.5M more steps stayed at lift 0.

## Not answered

A ratchet on the ball's height does not turn a 1% grasp into a lift: a grasp is rare (at most 1.4% of stand starts per window), and when it happens the ball rises almost not at all, so there is no height to pay.
Whether the grasp slips or the hand closes on the ball without pulling it up is not known; the next step is the grasp itself (a reward for finger contact on the pedestal ball, or a start with the hand already near it), not a bonus after it.
