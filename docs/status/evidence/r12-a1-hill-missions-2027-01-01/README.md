# A1 missions: the deployed policy against r3, again (January 1, 2027)

**Status:** stopped after the MuJoCo half, which decided it. The deployed policy
stays and r3 is not adopted.

## Why again

On December 31, r3 passed 2 of 11 missions and the deployed policy 5 of 11
([round](../r12-slope-training-2026-12-26/README.md#a1-r3-on-the-hill-missions-december-31)).
Two things have changed since:

- MuJoCo's hills pushed feet sideways. On the
  [corrected hills](../r12-heightfield-feet-2027-01-01/README.md) r3 follows
  every command at 15° without a fall.
- The A1 now ends a goal at its closest approach, and feet no longer creep
  downhill on MuJoCo.

Isaac's hills never had the fault, and r3 passed none of 3 there against 2 of 3.
The correction alone therefore gives no reason to expect a win on Isaac.

## Setup

Both policies drive the same 16 missions, in turn, on the same code:
MuJoCo and Isaac, six goal pairs on `generated_hills_legged` and two on
`nav_obstacle` (`cells.txt`), 32 missions in all. Hill pairs 1 to 3 and both
flat pairs come from earlier rounds. Hill pairs 4 to 6 are the mission's own
draws for the next three seeds, and neither policy had driven them.

## Rules, fixed before the round

A mission passes if the script reports `passed`, both goals are at most 0.25 m
off by the simulator's pose and the robot stops within 1.0 s of a cancel.

r3 replaces the deployed policy only if it passes more missions in total and no
simulator passes fewer. Every run counts.

## Results

On MuJoCo the deployed policy passes 6 of 8 missions and r3 passes 4 of 8. That
settles the rule: one simulator already passes fewer with r3, whatever Isaac
would give. The round was therefore stopped by hand at the start of its Isaac
half, after one mission with the deployed policy. r3 drove none there.

Truth error at goal A and goal B, and the time to stop after the cancel:

| MuJoCo mission | Deployed | | r3 | |
|---|---|---|---|---|
| Hills 1 | 0.09 m, 0.09 m, 0.80 s | pass | 0.20 m, 0.63 m, 0.60 s | fail |
| Hills 2 | 0.13 m, 0.27 m, 0.96 s | fail | 0.13 m, 0.19 m, 0.50 s | pass |
| Hills 3 | 0.05 m, 0.31 m, 0.42 s | fail | 0.12 m, 0.76 m, 0.66 s | fail, fell |
| Hills 4 | 0.05 m, 0.04 m, 0.74 s | pass | 0.40 m, goal B aborted, 0.62 s | fail |
| Hills 5 | 0.12 m, 0.07 m, 0.78 s | pass | 0.21 m, 0.05 m, 0.62 s | pass |
| Hills 6 | 0.05 m, 0.19 m, 0.90 s | pass | 0.28 m, 0.62 m, 0.62 s | fail |
| Obstacle 1 | 0.07 m, 0.15 m, 0.90 s | pass | 0.09 m, 0.09 m, 0.60 s | pass |
| Obstacle 2 | 0.06 m, 0.02 m, 0.92 s | pass | 0.03 m, 0.07 m, 0.60 s | pass |

- r3 tilts 37 to 39° on each hill mission that stays up and 23° on the flat
  ones. The deployed policy tilts 15 to 19° and 7°.
- r3 fell at the end of hill mission 3. The deployed policy never fell.
- r3 stops faster after the cancel.
- On hill missions 1, 3 and 6 Nav2 reported goal B as reached, and the robot
  ended 0.62 to 0.76 m away from it. The pose estimate explains only part of
  that: it was 0.14 to 0.32 m off, and by the estimate itself the robot also
  ended 0.34 to 0.49 m from the goal. In mission 3 the robot fell there. What
  moves it past the goal in the other two was not investigated.

The mission reports are in `reports/`.
