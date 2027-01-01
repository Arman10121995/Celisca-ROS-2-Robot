# The G1's physics rate on PyBullet

Status: adopted. At 1000 Hz 6 of 12 missions pass without a fall; at 500 Hz none of 12, with one fall.

## The fault

On PyBullet the G1 reaches a goal and then wanders off it. In [round 1](../r12-pybullet-walking-2027-01-01/README.md) it
took 1 to 8 s to come to rest and missed hill goals by 0.27–0.32 m.

It creeps forward whatever it is told. `launch_gap_probe.py` of the
[clock round](../r12-pybullet-clock-2027-01-01/README.md), run with turns and with a zero command, shows about 0.07 m/s
in all of them. `creep_probe.py` changes one thing at a time (flat ground, no ROS, body-frame means over 6 s, `creep.json`):

| Setting | Told to stand: forward speed in m/s | Turning left / right at 0.7 rad/s: forward speed in m/s |
|---|---|---|
| 500 Hz, as launched | 0.073 | 0.070 / 0.074 |
| 1000 Hz | -0.023 | 0.013 / -0.011 |
| 2000 Hz | 0.000 | -0.003 / -0.015 |
| 500 Hz, no link damping | 0.081 | 0.071 / 0.072 |
| 500 Hz, spinning friction 0.01 | 0.079 | 0.068 / 0.075 |
| 500 Hz, friction anchors | 0.004, but 0.032 sideways | 0.068 / 0.070 |
| 500 Hz, 200 solver iterations | 0.075 | 0.067 / 0.071 |
| 500 Hz, no contact slop | 0.082 | 0.072 / 0.076 |
| 500 Hz, joint inertia times 4 | falls | falls |

The likely reason is the joint control law in `joint_pd.py`. To stay stable it divides each torque by a factor that
grows with the time step, 1.1 to 1.4 for the hips and waist at 500 Hz. The factor is right for a leg in the air but too
large for one that carries the robot, so the standing leg is softer than in training. Assuming four times the joint
inertia instead makes the G1 fall, so the factor cannot simply be dropped; shorter steps reduce it.

`offline-rates.json` (`walk_probe.py`, all commands, flat and 15° uphill) shows the G1's body 2 to 6 cm higher at
1000 Hz on the flat, 1 to 2.5 cm on the slope, and closer to its command when it stands, turns, steps sideways or backs up. Forward on the flat it is slower:
0.35 instead of 0.40 m/s for a command of 0.4. It fell at no rate.

The A1, B2 and Go2 stand still at 500 Hz and walk about the same at 1000 Hz. They keep 500 Hz.

## The change

`rate.patch` adds the key `pybullet_legged_physics_rate` to `robots.yaml` and sets it to 1000 for the G1 alone. The
simulation runs slower: offline at 2.9 to 3.2 times real time instead of about 5.4, and the missions already run at 0.65 of
real time at 500 Hz.

## The round

`run_all.sh` drives the six goals of `cells.txt` twice with each setting, 12 missions each. The first run at 500 Hz is
round 2 of the clock round. Each setting also gets two walking screens.

Rules, fixed before the round:

1. A mission passes if the mission script accepts it, both goals are reached within 0.25 m of the true pose and the
   robot stops in under 1.0 s.
2. 1000 Hz stays if more of its 12 missions pass than at 500 Hz and it falls in no more of them. Otherwise the patch is
   taken back.
3. If it stays, its 12 missions replace the 500 Hz ones in the support matrix, also where they are worse.
4. Every run counts.

## Results

January 1, 2027. All 24 missions ran (`500/`, `1000/`; the first runs at 500 Hz are in the
[clock round](../r12-pybullet-clock-2027-01-01/README.md)). Errors are the distance to the goal by simulator truth.

| Map, goal pair | 500 Hz, two runs: error at A / B in m | 1000 Hz, two runs: error at A / B in m |
|---|---|---|
| nav_obstacle 1 | 0.23 / 0.25, 0.33 / 0.17 | **0.07 / 0.10**, **0.14 / 0.09** |
| nav_obstacle 2 | 0.13 / 0.14, 4.25 / 0.20 | **0.09 / 0.17**, 0.04 / 0.32 |
| nav_obstacle 3 | 0.29 / 0.34, 0.14 / 0.11 | **0.07 / 0.17**, **0.09 / 0.12** |
| hills 1 | 0.33 / 2.48, 0.29 / 3.52 (fell) | 0.32 / 0.09, 0.31 / 0.03 |
| hills 2 | 0.39 / 0.90, 0.06 / 1.26 | 0.34 / 0.09, 0.32 / 0.31 |
| hills 3 | 0.23 / 0.50, 0.35 / 1.00 | 0.26 / 0.21, **0.14 / 0.24** |
| **Passed** | **0 of 12** | **6 of 12** (flat 5 of 6, hills 1 of 6) |

Passed missions are bold. By rule 2 the G1 keeps 1000 Hz, and by rule 3 these 12 missions go into the support matrix.

- **It stops properly now.** It comes to rest in 0.58 to 0.82 s; at 500 Hz it took 1.04 s or more in every mission. Two
  missions at 500 Hz kept their errors within 0.25 m and failed on that alone.
- **Every goal is reported as reached.** At 500 Hz Nav2 gave up on 9 of 24.
- **It costs little speed.** The missions run at 0.61 of real time instead of 0.64.
- **The screen is at its limit.** One of the two walking screens passes. The robot covers 0.70 of the commanded distance
  forward, and 0.70 is the limit. At 500 Hz it covered 0.11.
- **What still fails on the hills is the turn at the goal.** `turn_drift.py` shows that the robot comes within 0.12 m of
  the goal in five of the six misses and then moves 0.14 to 0.31 m while it turns on the spot to the requested heading.
  Nav2 does not check the position again after that. In the sixth it never came that close.
