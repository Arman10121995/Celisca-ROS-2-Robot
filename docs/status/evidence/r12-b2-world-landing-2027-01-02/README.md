# B2: r6 again, with the landing penalty measured downwards (January 2, 2027)

**Status: trained, all seven rules hold. The missions against the deployed policy are queued.** The rules below were written
before the run.

## The fault

[r6](../r12-b2-balanced-gait-2027-01-02/README.md#results) climbs and follows slow commands, but stamps. Its landing
penalty measured the foot's speed along the tilted shin instead of downwards, so it could avoid the penalty without landing
softly.

## The change

Only the sensor: the foot speed is now measured in the world frame. Everything else is r6's: start from the deployed policy, gait
reward 0.15, landing weight 1, delay at most 10 ms, 1,500 iterations, seed 1 ([run_training.sh](run_training.sh)).

Weight 1 still fits. This is what the finished policies pay per second on a 15° slope, measured downwards:

| Command | Deployed | r6 | r4 |
|---|---|---|---|
| 0.4 m/s forward | 0.14 | 2.37 | 7.82 |
| 0.2 m/s forward | 0.00 | 1.53 | 7.30 |
| 0.5 rad/s | 0.25 | 1.21 | 6.04 |

At 0.4 m/s r6 earns about 1.9 points per second more than the deployed policy for its speed and its gait. Walking as it does
now costs it 2.4, walking softly costs next to nothing.

## Rules

r7 may drive missions only if all seven hold ([judge.py](judge.py)). The first six are
[r6's](../r12-b2-balanced-gait-2027-01-02/README.md#rules), limits unchanged:

1. Median body height is at least 0.85 of the standing height, walking and after a stop.
2. No falls in 216 starts on level ground, at most 2 of 216 on each of 15° and 25°.
3. At 0.2 m/s forward it reaches at least half the speed, on level ground and on 15°.
4. At three commands on level ground it is closer to the command than the deployed policy in at least two, and at most 0.1
   further off in the third.
5. The fastest 1 % of landings are at most 1.5 m/s (`landing_speed.py`).
6. On 7° and 15°, at 0.4 and 0.6 m/s, it keeps at least half the command up, across and down, without a fall.
7. New: in those same cases no median speed exceeds 1.5 times the command. r6 fails it downhill at 15°.

Its missions ([run_missions.sh](run_missions.sh)) are then the 24 goal pairs on MuJoCo, Isaac and PyBullet
[fixed for r6](../r12-b2-r6-missions-2027-01-02/README.md), each driven by both policies. The mission rules are r6's too: r7
replaces the deployed policy only if it passes more in total and no simulator passes fewer.

It is one run with one seed. The last checkpoint is judged. A failed rule is reported as it is, and the limits stay.

## Results

### Training

All seven rules hold ([judgement.txt](judgement.txt), [landing_speed.txt](landing_speed.txt)):

| Rule | Limit | r7 |
|---|---|---|
| 1 Lowest median body height | 0.85 | 0.976 |
| 2 Falls on level ground, 15°, 25° | 0, 2, 2 of 216 | 0, 0, 0 |
| 3 Share of 0.2 m/s reached on level ground, 15° | 0.5 | 0.92, 0.91 |
| 4 Distance from three commands, r7 / deployed | closer in two | 0.07 / 0.59, 0.02 / 0.15, 0.05 / 0.17 |
| 5 Fastest 1 % of landings | 1.5 m/s | 1.12 m/s (r6: 2.87) |
| 6 and 7 Speed on slopes | 0.5 to 1.5 times the command, no fall | see below |

| Slope | Command | Up | Across | Down |
|---|---|---|---|---|
| 7° | 0.4 m/s | 0.29 | 0.38 | 0.46 |
| 7° | 0.6 m/s | 0.50 | 0.62 | 0.64 |
| 15° | 0.4 m/s | 0.26 | 0.41 | 0.49 |
| 15° | 0.6 m/s | 0.44 | 0.65 | 0.68 |

So with the corrected sensor the landing penalty works. This is still one seed, measured in the trainer's MuJoCo model only.

### Missions

Pending.
