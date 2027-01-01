# The G1's physics rate on PyBullet

Status: planned.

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

Pending.
