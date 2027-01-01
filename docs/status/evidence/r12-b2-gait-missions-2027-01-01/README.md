# B2 missions: the deployed policy against r4 (January 1, 2027)

**Status:** queued behind the corrected MuJoCo hills. Runs only if r4 meets the four rules of
[the training](../r12-b2-gait-reward-2027-01-01/README.md); `judge.py` checks
them and `run_all.sh` stops if one fails. It reads the measurements on the
[corrected hills](../r12-heightfield-feet-2027-01-01/README.md), where all four
hold. The first ones were made on hills that pushed feet sideways, and three
rules failed there.

## Setup

Both policies drive the same 16 missions, in turn, on the same code:
MuJoCo and Isaac, six goal pairs on `generated_hills_legged` and two on
`nav_obstacle` (`cells.txt`), 32 missions in all.

Hill pairs 1 to 3 and both flat pairs are the ones earlier rounds used. The
deployed policy passes nearly all of them, so they alone could hardly show an
improvement. Hill pairs 4 to 6 are new: `new_goals.py` draws them with the
mission's own rules and the next three seeds, before either policy drove them.

## Rules

A mission passes if the script reports `passed`, both goals are at most 0.25 m
off by the simulator's pose and the robot stops within 1.0 s of a cancel.

r4 replaces the deployed policy only if it passes more missions in total and no
simulator passes fewer. Every run counts.

## Results

Pending.
