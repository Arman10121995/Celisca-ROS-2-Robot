# B2 missions: the deployed policy against r6 (January 2, 2027)

**Status: not driven.** r6 fails [rule 5 of its training](../r12-b2-balanced-gait-2027-01-02/README.md#results), so the round
may not start. The [seventh run](../r12-b2-world-landing-2027-01-02/README.md) keeps these goals and rules. The rules below were written before the last checkpoint of r6 existed.

The round starts only if r6 meets all six rules of [its training](../r12-b2-balanced-gait-2027-01-02/README.md#rules).
[judge.py](judge.py) checks them.

## Setup

Both policies drive the same 24 goal pairs in turn ([cells.txt](cells.txt)): the 16 pairs of
[r4's round](../r12-b2-gait-missions-2027-01-01/README.md) on MuJoCo and Isaac, as announced, and the same eight on
PyBullet. PyBullet is added because the deployed policy fails most of its recorded hill missions there.

Both drive at the speeds the B2 has when the round starts. The [walking-speed round](../r12-b2-walking-speed-2027-01-02/README.md)
runs before and may raise them from 0.5 to 0.6 m/s.

## Rules

1. A mission passes if the script reports `passed`, both goals are at most 0.25 m off by the simulator's pose, and the
   robot stands within 1.0 s of Stop.
2. r6 replaces the deployed policy only if it passes more missions in total and no simulator passes fewer.
3. Every run counts; none is repeated for its result.
4. The round may be stopped early only when the remaining missions can no longer change the verdict.

Added before the run: the [round on the PyBullet motor law](../r12-pybullet-pd-law-2027-01-02/README.md) comes first. Both settings
here use the law it chooses.

## Results

None: r6 was not allowed to drive.
