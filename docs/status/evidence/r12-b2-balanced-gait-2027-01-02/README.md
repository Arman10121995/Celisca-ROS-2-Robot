# B2: a gait reward that does not outweigh speed (January 2, 2027)

**Status: trained, not adopted. r6 climbs, but it stamps: five of the six rules hold, the landing rule fails**
([results](#results)). The landing penalty it trained with measured the wrong speed. The
[seventh run](../r12-b2-world-landing-2027-01-02/README.md) repeats it with the right one. The rules below were written
before the run.

## The fault

The fourth B2 hill policy, r4, [hardly moves uphill](../r12-uphill-2027-01-02/README.md) at the speed navigation sends.
Its training log shows how that came about. Speed error fell to 0.12 m/s within 200 iterations, with the hills already at
full steepness, and then rose to 0.20 by iteration 1,400 while the gait rewards kept growing. Those rewards added about
1.5 points per second over the run; the lost speed cost only 0.6 to 0.75.

## The change

r6 starts from the deployed policy, as r4 did. Three settings differ ([run_training.sh](run_training.sh)):

- **Gait reward 0.15 instead of 0.45.** The same gain in gait is then worth 0.5 points per second, less than the speed
  it cost. At 0.2 m/s standing still still earns less than walking.
- **Delay at most 10 ms instead of 20.** In a running MuJoCo launch the targets arrive 1 to 8 ms after the joint state.
- **Soft landings, weight 1**, from the [fifth run that was never started](../r12-b2-soft-landing-2027-01-01/README.md),
  because r4 stamps.

1,500 iterations. The last checkpoint is the one that is judged.

## Rules

r6 may drive paired missions only if all of these hold. The first five are r5's, unchanged.

1. Median body height is at least 0.85 of the standing height, walking and after a stop.
2. No falls in the 216 starts on level ground, and at most 2 of 216 on each of 15° and 25° hills.
3. At 0.2 m/s forward it reaches at least half the speed (median), on level ground and on 15° hills.
4. At 0.4 m/s forward, 0.8 rad/s, and 0.4 m/s with 0.4 rad/s on level ground it is closer to the command than the
   deployed policy in at least two of the three, and at most 0.1 further off in the third.
5. The fastest 1 % of landings are at most 1.5 m/s.
6. New: on 7° and 15° slopes, at 0.4 and 0.6 m/s, with the launch's 2 ms physics step and a 4 ms delay, it keeps at least
   half the command in each of up, across and down, without a fall ([judge.py](judge.py)).

The deployed B2 policy itself fails rules 3 and 6: it stands still downhill at 0.4 m/s.

Its missions are then the 16 pairs of [r4's round](../r12-b2-gait-missions-2027-01-01/README.md), goals included. It
replaces the deployed policy only if it passes more in total and no simulator passes fewer.
Added January 2, before the last checkpoint existed: [the round](../r12-b2-r6-missions-2027-01-02/README.md) also drives the
eight pairs on PyBullet, 24 in all.

It is one run with one seed. A failed rule is reported as it is, and the limits stay.

## Results

All 1,500 iterations ran; the last checkpoint is judged ([verdicts](judgement.txt), [speeds](r6-tracking.json),
[heights](r6-height.json), [landings](landing_speed.txt), [slopes](r6-uphill.json)).

| Rule | Result | |
|---|---|---|
| 1. Body height | lowest median 0.94 of the standing height | holds |
| 2. Falls | 0 of 216 on each of level ground, 15° and 25° | holds |
| 3. 0.2 m/s | 0.91 of it on level ground, 0.88 on 15° | holds |
| 4. Distance from the command, r6 / deployed | 0.11 / 0.59 at 0.4 m/s, 0.00 / 0.15 at 0.8 rad/s, 0.06 / 0.17 with both | holds |
| 5. Fastest 1 % of landings | 2.87 m/s, limit 1.5 | **fails** |
| 6. Slopes | at least 0.32 m/s of 0.4 and 0.49 m/s of 0.6, no fall | holds |

r6 therefore drives no missions, and the deployed policy stays.

**The smaller gait reward cured r4's fault.** The speed error stayed between 0.10 and 0.11 m/s throughout training; r4's rose from
0.12 to 0.20. Uphill at 15° r6 reaches 0.33 m/s of 0.4.

**Why it stamps.** The penalty read the foot speed from a MuJoCo `velocimeter`. That sensor reports in the frame of the
foot, which tilts with the shin, so the penalty charged the speed along the shin and not the speed downwards. r6 learned to
swing its feet down with a tilted shin: the penalty fell to 0.04 points per second while the feet stayed fast. The trainer
now measures in the world frame (`framelinvel`), and a test compares it with the motion of the foot.

Downward speed at touchdown in the world frame, level ground, 0.4 m/s, 2 ms physics
([touchdowns.py](touchdowns.py), [output](touchdowns.txt)):

| Policy | Median | Fastest 10 % | Fastest 1 % |
|---|---|---|---|
| deployed | 0.96 m/s | 2.00 | 2.72 |
| r6 | 3.14 m/s | 3.81 | 3.97 |
| r4 | 4.12 m/s | 4.66 | 4.78 |

These are higher than rule 5's figures because they catch the moment of contact; `landing_speed.py` samples once per policy
step. Its limit applies to its own figures.

**A fault no rule covered: r6 runs away downhill.** On 15° it walks down at 0.83 m/s when told 0.4, and at 1.42 when told
0.6. r4 did it too (1.06 at 0.4). The seventh run has a rule against it.
