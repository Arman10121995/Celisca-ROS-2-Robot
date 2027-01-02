# ANYmal: train again with the B2's recipe (January 2, 2027)

**Status: queued.** The rules below were written before the run.

## Why

The ANYmal still walks with `anymal_walk_r2` from November. That policy has three faults:

- It passes the drive check on Isaac in only 2 of 3 runs. Once the robot kept moving after the stop.
- It crouches at about two thirds of the standing height. A continued training with a height reward of weight -10
  ([r3](../r12-anymal-r3-2026-12-27/README.md)) did not cure that and walked slower.
- It cannot climb. This was not measured before. Median speed in m/s up / across / down, 4 ms delay
  ([r2-uphill.json](r2-uphill.json)); no robot fell:

| Command | Level | 7° | 15° |
|---|---|---|---|
| 0.4 m/s | 0.37 / 0.37 / 0.37 | 0.22 / 0.24 / 0.54 | -0.01 / 0.00 / 0.59 |
| 0.6 m/s | 0.65 / 0.65 / 0.65 | 0.33 / 0.33 / 0.77 | -0.01 / 0.00 / 0.97 |

r2 also lands hard: the fastest 1 % of its landings reach 2.17 m/s.

The B2 had the same faults. Its [seventh run](../r12-b2-world-landing-2027-01-02/README.md) met all its training rules with a
gait reward, a landing penalty, a mirror loss and hills up to 25°. The ANYmal has never been trained that way.

## The run

[run_training.sh](run_training.sh), 2,048 robots on the GPU, one seed, last checkpoint judged:

1. 1,500 iterations from scratch with the normal speed tolerance. Starting from r2 would start from its crouch.
2. 1,500 more with the B2's stricter settings: tolerance 0.1, entropy 0.001, and three in ten commands each slow or along a
   single axis.

Differences from the B2: the ANYmal's speed reward is a third of the B2's (1.0 instead of 3.0). Gait reward and landing penalty
are therefore a third too (0.05 and 0.33). The height reward is now -40, as for the B2, Go2 and A1. At -10, walking 0.17 m
too low cost only 0.3 of the 1.5 points for speed.

Both stages were tried with 16 robots on one processor core beforehand. That shows that they run, not that they learn.

## Rules

r4 replaces r2 as the recommended policy only if the first five hold ([judge.py](judge.py)):

1. Three drive checks on Isaac and one on MuJoCo all pass. The limits of the check are unchanged.
2. No falls in 216 starts on level ground.
3. At 0.4 m/s forward its speed is no further from the command than r2's (0.128 off).
4. The median body height is at least 0.85 of the standing height, walking and after a stop.
5. The fastest 1 % of landings are at most 1.5 m/s.
6. Hill missions follow only if it also keeps 0.5 to 1.5 times the command up, across and down on 7° and 15° at 0.4 and
   0.6 m/s without a fall, and falls in at most 2 of 216 starts on each of 15° and 25°.

If one of rules 1 to 5 fails, r2 stays and the failure is reported as it is.

## Results

Pending.
