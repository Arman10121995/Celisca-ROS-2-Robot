# B2: a reward for stepping, so that slow commands move the robot

January 1, 2027. **Status: trained; all four rules hold on corrected ground, the paired
missions are queued.** The rules below were written before the run.

## The fault

Told to walk at 0.2 m/s or sideways, the deployed B2 policy stands still, and so
do the three policies trained here (r1 to r3, see
[the slope training](../r12-slope-training-2026-12-26/README.md)). Navigation
slows the robot down near a goal, so this costs missions.

Standing still under a slow command is cheap: the robot still earns most of the
speed reward (see the check below), and nothing pays it for lifting a foot. The old
`feet_air_time` term only pays at touchdown, and only for steps longer than its
target time.

## The change

`--gait-reward` in the trainer adds two terms from Isaac Lab's Spot task
(v2.1.0, BSD-3-Clause). Neither depends on the commanded speed.

- `stepping`: while the robot should move, each foot earns reward as long as its
  present swing or stance is shorter than 0.3 s. Without a command it earns
  reward for keeping its feet down.
- `trot`: diagonal feet should swing together and the two diagonals in turn.

Their weights are 0.45 times Spot's, because the B2's speed rewards are 0.45
times Spot's too (4.5 against 10). `feet_air_time` is left out.

Three more settings differ from r3:

- **Mirror loss 0.5.** r2 and r3 were lopsided and mirrored samples could not
  correct that.
- **Sticking contacts.** The launch has used them for the B2 since January 1.
- **Critic first.** For the first 50 iterations only the critic learns, so that
  the policy does not change before its value estimates mean something.

The run starts from the deployed policy and not from r3: the deployed policy has
never fallen in these measurements, and r3 had learned to stand still.
2,048 robots, 3,000 iterations, seed 1, on the GPU (`run_training.sh`).

### Check before the run

What the deployed policy would earn per second with these weights, on level
ground (two robots, 2 s, MuJoCo; at most 4.5 for speed, 2.7 for `stepping` and
4.5 for `trot`):

| Command | Speed | `stepping` | `trot` |
|---|---|---|---|
| Stand | 4.50 | 2.70 | 0.00 |
| Forward 0.2 m/s (stands still) | 4.04 | 0.05 | 0.12 |
| Sideways 0.3 m/s (stands still) | 3.59 | 0.00 | 0.14 |
| Forward 0.4 m/s | 3.83 | 0.94 | 1.11 |
| Forward 0.8 m/s | 4.03 | 0.62 | 3.23 |

So at 0.2 m/s standing still already earns 90 % of the speed reward. With the
new terms it earns 4.2 of 11.7 points instead, and a trot earns the rest.

## Rules

Both policies are measured with the same starts, commands and contacts.

r4 drives hill missions only if all of these hold:

1. Median body height is at least 0.85 of the standing height, walking and after
   a stop.
2. No falls in the 216 starts on level ground, and at most 2 of 216 on each of
   15° and 25° hills.
3. At 0.2 m/s forward it reaches at least half the speed (median), on level
   ground and on 15° hills.
4. At the commands navigation sends (0.4 m/s forward, a 0.8 rad/s turn, 0.4 m/s
   with 0.4 rad/s), on level ground, it is closer to the command than the
   deployed policy in at least two of the three, and at most 0.1 further off in
   the third.

In the missions both policies get the same goals. r4 replaces the deployed policy
only if it passes more missions in total and no simulator passes fewer.

It is one run with one seed. A failed rule is reported as it is, and the limits
stay.

## Results

The dead zone is gone: at 0.2 m/s the robot walks. On 15° hills it reaches 0.97 of
a sideways 0.2 m/s, where the deployed policy stands still.

The rules were applied twice, because the first measurement was made on faulty
ground. MuJoCo pushed deeply pressed feet sideways out of the hills; the
[cause and correction](../r12-heightfield-feet-2027-01-01/README.md) have their own
report, which shows the same policy on a true inclined plane. Training was not
affected (MuJoCo Warp has its own collision code).

| Rule | Faulty hills (`r4-*.json`) | Corrected hills ([rejudge](../r12-heightfield-feet-2027-01-01/rejudge/)) |
|---|---|---|
| 1. Lowest median height, at least 0.85 | 0.810, fails | 0.937, holds |
| 2. Falls of 216 at 0° / 15° / 25°, at most 0 / 2 / 2 | 0 / 17 / 23, fails | 0 / 0 / 0, holds |
| 3. Share of 0.2 m/s, level / 15°, at least 0.5 | 0.54 / −0.18, fails | 0.54 / 0.87, holds |
| 4. Distance from the command on level ground, r4 against deployed: 0.4 m/s, 0.8 rad/s, both | 0.28 / 0.59, 0.01 / 0.15, 0.17 / 0.17, holds | the same (level ground) |

The limits were not changed. That the corrected ground is the right one rests on
the plane, not on this result: on a plane r4 walks as it does on the corrected
hills, and the same correction leaves the deployed policy's numbers close to the
plane's.

**r4 stamps.** In the fastest 1 % of landings a foot comes down at 4.2 m/s, the
deployed policy's at 0.9 m/s, and its feet press 12–15 mm into the soft contacts
instead of 3 mm ([probe](landing_speed.py), [output](landing_speed.txt)). No rule
covers this, so it does not keep r4 from the missions. But it would be hard on a
real robot, and the next run with these rewards needs a term for soft landings.

**r4 does not climb.** The rules' measurement starts with random headings and
reports their average. Started straight uphill at 0.4 m/s, r4 stands still
([January 2](../r12-uphill-2027-01-02/README.md)). It failed the first three
[mission pairs](../r12-b2-gait-missions-2027-01-01/README.md), which the deployed
policy passed, and is not adopted.
