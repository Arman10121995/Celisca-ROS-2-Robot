# A1 missions: the deployed policy against r3, again (January 1, 2027)

**Status:** queued behind the other rounds of January 1.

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

Pending.
