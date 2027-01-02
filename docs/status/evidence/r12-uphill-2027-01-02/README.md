# Can a walking policy climb? (January 2, 2027)

**Result:** the B2 policies r3 and r4 cannot, and the usual training judge did not show it. The deployed policies of the
B2, A1 and Go2 can. r4 could climb early in its training and lost it later.

## Why

[r4 lost its first three hill missions](../r12-b2-gait-missions-2027-01-01/README.md) while the deployed policy passed
all three, although r4 had passed every rule set before the round. `slope_tracking.py`, the judge behind those rules,
starts robots at random headings and reports the average. A policy that stands still uphill and hurries downhill looks
normal there.

[uphill.py](uphill.py) starts four robots each facing up, across and down a uniform slope on MuJoCo's corrected ground,
lets them stand for two seconds and then walks them straight ahead. It reports the speed along the trunk over the last 5
of 10 s. The policy runs through the deployed code at the launch's 2 ms physics step.

## The delay it uses

[launch_delay.py](launch_delay.py) listened for 10 s to a B2 mission on MuJoCo that ran at 0.98 of real time. The joint
targets came 1.2, 4.4 and 7.9 ms after the joint state they answer (5th, 50th and 95th percentile, wall time), and no
joint state was used twice. The judge therefore delays targets by 4 ms. The B2 was trained with up to 20 ms.

## Speeds

Median speed in m/s up / across / down, 4 ms delay. "Fell" counts robots out of the 12 of that cell.

| Policy | Command | Flat | 7° | 15° |
|---|---|---|---|---|
| B2 deployed | 0.4 | 0.27 / 0.24 / 0.23 | 0.30 / 0.25 / 0.12 | 0.32 / 0.33 / 0.06 |
| B2 deployed | 0.6 | 0.51 / 0.51 / 0.51 | 0.55 / 0.50 / 0.48 | 0.59 / 0.51 / 0.48 |
| B2 r3 | 0.4 | 0.50 / 0.50 / 0.49 | 0.00 / 0.40 / 0.62 | 0.00 / 0.19 / 0.61 |
| B2 r3 | 0.6 | 0.76 / 0.74 / 0.75 | 0.24 / 0.65 / 0.87 | 0.00 / 0.39 / 0.91 |
| B2 r4 | 0.4 | 0.20 / 0.21 / 0.21 | −0.03 / 0.30 / 0.41 | −0.35 / 0.59 / 0.64, 1 fell |
| B2 r4 | 0.6 | 0.41 / 0.40 / 0.40 | 0.15 / 0.53 / 0.59 | −0.20 / 0.75 / 1.00, 1 fell |
| A1 deployed | 0.4 | 0.36 / 0.36 / 0.36 | 0.32 / 0.35 / 0.38 | 0.32 / 0.31 / 0.37 |
| A1 deployed | 0.6 | 0.56 / 0.56 / 0.56 | 0.55 / 0.55 / 0.57 | 0.56 / 0.54 / 0.58 |
| A1 r3 | 0.4 | 0.44 / 0.44 / 0.44 | 0.42 / 0.46 / 0.47 | 0.39 / 0.52 / 0.52, 1 fell |
| A1 r3 | 0.6 | 0.66 / 0.66 / 0.66 | 0.63 / 0.68 / 0.69 | 0.59 / 0.72 / 0.77, 1 fell |
| Go2 deployed | 0.4 | 0.35 / 0.35 / 0.35 | 0.37 / 0.35 / 0.32 | 0.40 / 0.35 / 0.33 |
| Go2 deployed | 0.6 | 0.53 / 0.53 / 0.53 | 0.55 / 0.53 / 0.50 | 0.59 / 0.54 / 0.50 |

- At 0.4 m/s r3 stands still uphill and r4 slides or walks backwards. Both hurry downhill.
- The deployed B2 policy climbs, but nearly stands still down a 15° slope at 0.4 m/s. It follows 0.6 m/s in every
  direction. A [round with a faster command](../r12-b2-walking-speed-2027-01-02/README.md) is queued.
- With a 20 ms delay the deployed B2 falls in most cells (5 to 10 of 12). r3 still stands still uphill at 0.4 m/s there. The
  Go2 and the A1's r3 hardly change. All delays are in the JSON files.

## When r4 stopped climbing

The same judge on r4's own checkpoints, at a 0.4 m/s command. The speed error is the trainer's average over 40
iterations, landing is the speed of the fastest 1 % of footfalls ([landing_speed.py](../r12-b2-gait-reward-2027-01-01/landing_speed.py)):

| Iteration | Speed error, m/s | Flat | 7° | 15° | Landing, m/s |
|---|---|---|---|---|---|
| 250 | 0.12 | 0.48 / 0.48 / 0.48 | 0.52 / 0.49 / 0.46 | 0.56 / 0.52 / 0.48 | 1.7 |
| 300 | 0.12 | 0.57 / 0.55 / 0.54 | 0.58 / 0.58 / 0.56 | 0.57 / 0.63 / 0.54 | 2.0 |
| 350 | 0.12 | 0.57 / 0.56 / 0.57 | 0.56 / 0.61 / 0.55 | 0.56 / 0.60 / 0.50 | 1.9 |
| 450 | 0.13 | 0.53 / 0.52 / 0.53 | 0.45 / 0.51 / 0.61 | 0.39 / 0.57 / 0.67 | 3.0 |
| 600 | 0.16 | 0.54 / 0.54 / 0.55 | 0.43 / 0.49 / 0.66 | 0.10 / 0.42 / 0.79 | 2.5 |
| 1000 | 0.18 | 0.41 / 0.40 / 0.41 | 0.26 / 0.39 / 0.56 | 0.11 / 0.25 / 0.78 | 3.7 |
| 3,000 (r4) | 0.21 | 0.20 / 0.21 / 0.21 | −0.03 / 0.30 / 0.41 | −0.35 / 0.59 / 0.64, 1 fell | 4.2 |

Up to iteration 350 the policy climbs 15° faster than it is told. From 450 on climbing fades, speed error grows and feet
land harder, while the gait rewards rise (0.060 per step at iteration 300, 0.088 at the end). In this run the policy
traded speed for gait. The return did not show it: it rose from 127 at iteration 300 to 145 at 1,000.

That is not the only way to get there: r3 had no gait reward and does not climb either. It was trained on MuJoCo's
faulty slopes and with other settings, and its cause was not separated.

The checkpoints at 250 to 350 are not candidates for missions: they land at 1.7 to 2.0 m/s, and the limit set for the
[sixth run](../r12-b2-balanced-gait-2027-01-02/README.md) is 1.5. That run has a third of the gait reward, shorter
delays and a reward for soft landings, and must pass this judge before it drives a mission.

## Consequences

- Every trained walking policy goes through `uphill.py` before missions.
- Speed error is watched during training, not only the return, and early checkpoints are judged too.

`table.py` prints the table rows from the JSON files.
