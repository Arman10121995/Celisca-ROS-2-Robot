# A faster walking command for the B2 (January 2, 2027)

**Status: not adopted. 21 of 24 missions pass with 0.6 m/s, 23 with the present speeds** ([results](#results)). The rules
below were written before the round.

## What goes wrong

The deployed B2 policy does not follow slow commands. Navigation sends it 0.5 m/s, and 0.4 m/s near goals and in tight
curves. In recorded hill missions on PyBullet it stood for more than 100 s at 0.40 to 0.42 m/s on a 3 to 4° slope.

Offline, one robot on PyBullet ([pybullet_speeds.py](pybullet_speeds.py), forward speed in m/s, negative slopes are
walked downhill, no falls):

| Slope | Command 0.40 | 0.45 | 0.50 | 0.55 | 0.60 |
|---|---|---|---|---|---|
| −10° | 0.00 | 0.02 | 0.04 | 0.21 | 0.31 |
| −4° | 0.03 | 0.04 | 0.20 | 0.27 | 0.40 |
| 0° | 0.11 | 0.17 | 0.29 | 0.37 | 0.45 |
| 4° | 0.15 | 0.21 | 0.33 | 0.41 | 0.49 |
| 10° | 0.25 | 0.34 | 0.40 | 0.47 | 0.54 |

On MuJoCo's corrected ground ([uphill.py](../r12-uphill-2027-01-02/uphill.py), four robots per direction, median up /
across / down, 2 ms step, 4 ms delay, no falls):

| Command | Flat | 4° | 7° | 15° |
|---|---|---|---|---|
| 0.40 | 0.27 / 0.24 / 0.23 | | 0.30 / 0.25 / 0.12 | 0.32 / 0.33 / 0.06 |
| 0.45 | 0.34 / 0.34 / 0.33 | 0.35 / 0.34 / 0.32 | 0.38 / 0.33 / 0.31 | 0.39 / 0.38 / 0.29 |
| 0.50 | 0.40 / 0.40 / 0.41 | 0.42 / 0.40 / 0.39 | 0.43 / 0.41 / 0.38 | 0.46 / 0.43 / 0.38 |
| 0.55 | 0.47 / 0.46 / 0.46 | 0.48 / 0.45 / 0.44 | 0.49 / 0.45 / 0.44 | 0.55 / 0.47 / 0.45 |
| 0.60 | 0.51 / 0.51 / 0.51 | | 0.55 / 0.50 / 0.48 | 0.59 / 0.51 / 0.48 |

0.6 m/s is the only command of these at which the B2 walks at least half as fast as told in every row of both tables.

## The change

[speed.patch](speed.patch) sets the B2's driving speed from 0.5 to 0.6 m/s and its two lowest speeds (near the goal and
in tight curves) from 0.4 to 0.6. Its real speed is then about 0.5 m/s. Everything else stays, the speed of its
recovery walk (0.4 m/s) included.

The risk is that it arrives faster and ends further past its goal. The round measures that.

## Rules, fixed before the results

1. 24 goal pairs ([cells.txt](cells.txt)) run with both settings in turn: six hill pairs and two flat pairs each on
   PyBullet, MuJoCo and Isaac. They are the pairs of the [r4 round](../r12-b2-gait-missions-2027-01-01/README.md), now
   on PyBullet too. The deployed policy walks in all of them.
2. A mission passes only strictly: the script passes, both goals within 0.25 m of the true pose, standing within 1.0 s of
   Stop.
3. The B2 gets the faster command if more of its missions pass in total and no simulator passes fewer. Otherwise it keeps
   its setting.
4. Every run counts; none is repeated for its result.
5. The round may be stopped early only when the remaining missions can no longer change the verdict.

Added before the run: the [round on the PyBullet motor law](../r12-pybullet-pd-law-2027-01-02/README.md) comes first. Both settings
here use the law it chooses.

## Results

All 48 missions ran ([reports](missions)). By rule 3 the B2 keeps its speeds: fewer missions pass in total, and fewer on
MuJoCo and on Isaac.

| Simulator | Present speeds | 0.6 m/s |
|---|---|---|
| PyBullet | 7/8 | 8/8 |
| MuJoCo | 8/8 | 6/8 |
| Isaac | 8/8 | 7/8 |
| Total | 23/24 | 21/24 |

- **PyBullet, hill pair 3, gained.** With the present speeds the robot stood on a 4° downhill slope while told to walk at
  0.5 m/s. Three attempts ended with "Failed to make progress", 6.25 m from the goal. At 0.6 m/s it walked through.
- **MuJoCo, hill pair 4 and flat pair 2, lost.** Navigation reported both goals as reached, but the robot came to rest 0.253 m
  and 0.279 m from them. By its own estimate it was 0.22 m away, outside the 0.15 m tolerance.
- **Isaac, hill pair 3, lost.** The robot circled its goal without reaching it, backed up against an obstacle and fell.

The circling has a simple cause. The B2 cannot turn faster than about 0.95 rad/s, whatever it is told. Its tightest
circle therefore grows with its speed ([turning.py](turning.py), commands above 0.8 rad/s):

| Simulator | Present speeds | 0.6 m/s |
|---|---|---|
| PyBullet | 0.46 m | 0.56 to 0.60 m |
| MuJoCo | 0.45 m | 0.53 to 0.55 m |
| Isaac | 0.40 m | 0.48 to 0.52 m |

The median error at the goals it reached was slightly smaller at 0.6 m/s on every simulator (0.07 to 0.12 m against 0.10 to
0.13 m).

A mixed setting (0.6 m/s on straight stretches, 0.5 m/s in curves and near goals) was not tried. The cause is the policy, which
does not answer slow commands, and the next [training](../r12-b2-world-landing-2027-01-02/README.md) works on that. The mixed
setting is the fallback if that training fails.
