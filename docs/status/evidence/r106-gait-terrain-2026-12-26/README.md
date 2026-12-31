# Multi-leg walking on uneven ground, four simulators (R10.6)

Experimental. In the first round (December 27, revision `b6d5c871`) **11 of 24
cases passed**. The octopod walks and the hexapod refuses the steep relief as it
should. The hexapod and the centipede turned too slowly, mainly because the round
asked for turn rates their gaits cannot reach. The
[second round](#second-round-december-31) at reachable rates passed 8 of 13. By the
newest run of each case, 19 of 24 pass: all eight of the hexapod, all eight of the
octopod and three of the centipede's eight. The criteria below were fixed before
the first run.

| World | Relief | Robots |
|---|---|---|
| `gait_low_relief` | 8 mm | hexapod, octopod, centipede |
| `gait_rough_relief` | 40 mm | octopod, centipede; the hexapod must refuse |

- Simulators: MuJoCo, PyBullet, Gazebo and Isaac, 24 cases, one run each.
- Each walking case drives forward for 40 s, turns left for 12 s, turns right
  for 12 s and stops. Times are simulated.
- Forward speed is 0.045 m/s and turning 0.12 rad/s. The hexapod uses
  0.025 m/s and 0.1 rad/s.

A walking case passes when all of these hold by simulator truth:

- every segment covers at least half of the commanded distance or angle,
- the body never tilts more than 0.3 rad,
- after the stop, the robot moves less than 0.03 m.

The refusal case passes when the gait does not arm, or stops itself because a
foot would leave its reach, and the hexapod stays upright. Its limit is
±7.5 mm of relief; the octopod's and centipede's is ±30 mm.

Before the first run, one gait fault was fixed that the saved-map rounds had
shown. The centipede measured the ground at each foot against that foot's own
trunk segment, so a slightly pitched trunk read as a ramp
([details](../r106-gait-terrain-nav-2026-12-26/README.md)).

## Results of the first round

Reports are in [results](results/). Each entry is the share of the command that
the body covered: forward / left / right.

| Case | MuJoCo | PyBullet | Gazebo | Isaac |
|---|---|---|---|---|
| Hexapod, 8 mm | turns too slow | turns too slow | turns too slow | turns too slow |
| Hexapod, 40 mm (must refuse) | pass | pass | pass | pass |
| Octopod, 8 mm | pass | pass | pass | pass |
| Octopod, 40 mm | pass | never armed | pass | pass |
| Centipede, 8 mm | turns too slow | never armed | turns too slow | turns too slow |
| Centipede, 40 mm | turns too slow | stopped, forward | stopped, left turn | stopped, right turn |

- **Octopod:** forward 0.73 to 0.91, turns 0.69 to 0.97.
- **Hexapod on 8 mm:** forward 0.79 to 0.85, left 0.39 to 0.48, right 0.37 to
  0.41. The limit is 0.5.
- **Centipede on 8 mm:** forward 0.68 to 0.71, turns 0.19 to 0.32. On 40 mm it
  completed only on MuJoCo: 0.71 / 0.24 / 0.25.
- In every completed case the tilt stayed at or below 0.031 rad and the robot
  moved at most 0.002 m after the stop.

**Sign error in the probe.** The hexapod's reports show a forward share of
-0.79 to -0.85. It did walk forward. The probe subtracted the offset between
the body and the walking direction (90° for this robot) instead of adding it.
This is corrected in `terrain_probe.py`. The saved reports keep the old sign, and
no verdict changes, because all four cases also fail on turning.

**Turning.** The gait limits how far a foot may travel in one step. The foot
farthest from the turning centre reaches that limit first, so a long robot can
only turn slowly. [turn_limit.py](turn_limit.py) computes the highest rates from
each `gait.yaml`:

| Robot | Farthest foot | Highest speed | Highest turn rate | Turn rate asked for | Best possible share |
|---|---:|---:|---:|---:|---:|
| Hexapod | 0.479 m | 0.024 m/s | 0.050 rad/s | 0.10 rad/s | 0.50 |
| Octopod | 0.378 m | 0.043 m/s | 0.115 rad/s | 0.12 rad/s | 0.96 |
| Centipede | 0.938 m | 0.033 m/s | 0.035 rad/s | 0.12 rad/s | 0.29 |

The rates are computed from the geometry; the centipede measured up to 0.32,
slightly above its value. The centipede could not reach half of the turn command on
any ground, and the hexapod only without any loss. They stay recorded as failed.

**PyBullet cases that never armed.** Fewer than half of the feet carried load,
and arming requires half ([review](../repeats-2026-12-29/README.md#terrain-acquisition-and-recovery)).
The gait has since gained a step that lowers unloaded feet before arming.

**Centipede stops on 40 mm.** Gazebo and PyBullet stopped because the feet did
not regain support within 10 s. Isaac stopped because a foot kept slipping.

## Second round, December 31

[run_turns.sh](run_turns.sh) was written before any of its results. It repeats
the failed robots and maps with the same pass marks. Three things change:

- The hexapod walks at 0.024 m/s and turns at 0.05 rad/s, the centipede at
  0.033 m/s and 0.035 rad/s. The octopod keeps its rates.
- Unloaded feet are lowered before arming.
- The probe has the corrected sign.

It has 13 cases, one run each: the hexapod on 8 mm and the centipede on 8 and
40 mm on all four simulators, and the octopod on 40 mm on PyBullet. Every run counts.

**8 of 13 passed** (revision `73144da0`, [reports](results-turns/)). Each entry is
the share of the command that the body covered: forward / left / right.

| Case | MuJoCo | PyBullet | Gazebo | Isaac |
|---|---|---|---|---|
| Hexapod, 8 mm | 0.89 / 0.85 / 0.83 | 0.85 / 0.93 / 0.82 | 0.82 / 0.78 / 0.75 | 0.84 / 0.80 / 0.79 |
| Centipede, 8 mm | 0.97 / 0.62 / 0.61 | **stopped, forward** | 0.97 / 0.71 / 0.68 | 0.96 / 0.66 / 0.70 |
| Centipede, 40 mm | 0.97 / 0.70 / **0.499** | **stopped, forward** | 0.96 / 0.88 / **0.43** | 0.96 / 0.78 / **0.47** |
| Octopod, 40 mm | not repeated | 0.72 / 0.71 / 0.72 | not repeated | not repeated |

In every completed case the tilt stayed at or below 0.025 rad and the robot moved
at most 0.002 m after the stop.

- **The hexapod now passes everywhere**, so the turn rate was the whole problem.
- **The centipede turns right too slowly on 40 mm**, on all three simulators that
  finished. The left turn before it passed each time. MuJoCo missed the limit of
  0.5 by 0.001, and that counts as a failure. Because the three simulators agree,
  the cause is more likely the gait on this patch of ground than one physics
  engine. The [turn-order check](#centipede-turns-in-another-order-december-31) below
  looks into it. On Isaac a slipping foot also caused one pause,
  after which the robot walks at half speed for 3 s.
- **On PyBullet the centipede cannot start walking.** It arms, but within 0.6 s
  too few feet carry load. It recovers and tries again, three times, and then
  stops as designed. This happens on 8 mm as well, so the height of the relief is
  not the cause. The same stop appears in the
  [saved-map repeats](../repeats-2026-12-29/README.md#centipede-foot-adjustment).

## Centipede turns in another order (December 31)

[run_turn_order.sh](run_turn_order.sh) drove the centipede over the 40 mm relief on
MuJoCo with the turns in other orders. These runs are a diagnosis and change no
verdict above. Each entry is the share of the commanded rate, in driving order
([reports](results-turn-order/)).

| Order | Shares |
|---|---|
| forward, right, left | 0.96 / 0.69 / 0.71 |
| forward, left, right, right, left | 0.97 / 0.74 / **0.49** / 0.57 / 0.73 |
| right, left, right | 0.62 / 0.93 / 0.79 |

- **The ground matters most.** The same right turn covers between 0.49 and 0.79 of
  its command, depending on where the robot stands. A right turn straight after
  walking forward passes.
- **Right is weaker on average**, 0.63 against 0.78 for left. The robot also drifts
  left by about 0.002 rad/s when it should walk straight. A drift of that size
  explains most of the gap.
- **There is no reserve.** The commanded 0.035 rad/s is already the most its stride
  allows, so a faster command cannot make up for the lost quarter.

So the 0.5 limit is missed on some patches of ground, not in every right turn. The
limit stays, and the centipede's 40 mm cases stay failed. Navigation corrects
the heading as it drives. This open-loop check does not. Why it drifts left is
not known.

## Reproduce

`run_terrain.sh [mujoco pybullet gazebo isaac]` runs the cases under the physics
lock. `terrain_probe.py` drives one case. Output goes to
`/workspace/molar/robot_lab_runtime/r106-gait-terrain-20261226`.
