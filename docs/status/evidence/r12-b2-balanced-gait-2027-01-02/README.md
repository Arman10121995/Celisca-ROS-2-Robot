# B2: a gait reward that does not outweigh speed (January 2, 2027)

**Status: queued.** The rules below were written before the run.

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

Pending.
