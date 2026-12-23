# Two vendor walking policies and three lab drives (R3.6, 2026-12-23)

Claude. Implemented, experimental. MuJoCo only, Display mode, flat empty world.

Five more robots move. The Menagerie originals stay display-only; each robot
here is a second profile of the same family.

| Profile | Robot | Motion from |
|---|---|---|
| `policy_pnd_adam_lite` | PNDbotics Adam Lite, 12 leg joints | the vendor's walking policy ([pnd_rl_gym](https://github.com/pndbotics/pnd_rl_gym) `002c1a4`, BSD-3-Clause) on the vendor's model |
| `policy_fourier_n1` | Fourier N1, 23 joints | the vendor's walking policy ([Wiki-GRx-Mujoco](https://github.com/FFTAI/Wiki-GRx-Mujoco) `5c30ece`, LGPL-3.0) on the vendor's model |
| `controlled_robot_soccer_kit` | Robot soccer kit, three omnidirectional wheels | a lab velocity drive |
| `controlled_skydio_x2` | Skydio X2 | a lab velocity-flight controller |
| `controlled_crazyflie_2` | Bitcraze Crazyflie 2 | the same flight controller |

**The flight controller uses the simulator's true pose and velocity.** There
is no estimator, wind or PX4, so the flights say nothing about hardware.

## Walking and driving screen

The screen of [2026-11-15](../r36-vendor-controllers-2026-11-15/README.md):
commands go through the operator input path (`/key_vel`), and motion is the
true root pose. Three rounds per robot, 9 runs. No run fell or raised a fault,
and the rounds of each robot agree within 0.03 m and 0.02 rad.

First round. Distance is along the robot's heading at the start of the phase.

| Robot | Before any command (3 s) | Forward 0.12 m/s (0.72 m) | Reverse (−0.72 m) | Turn 0.25 rad/s (1.5 rad) | Commands stop (3 s) |
|---|---:|---:|---:|---:|---:|
| Adam Lite | **0.54 m** | 0.49 m | **−0.25 m** | 0.92 rad | 0.06 m |
| Fourier N1 | −0.02 m | 0.64 m | −0.40 m | 1.04 rad | 0.02 m |
| Robot soccer kit | 0.00 m | 0.70 m | −0.70 m | 1.42 rad | 0.00 m |

Adam Lite steps 0.54 m forward when it starts. Leave a metre free in front of it.

## Flight screen

`scripts/screen_native_flight.py` takes off with the Drone controls' topic,
hovers, flies forward and sideways, turns, loses its command publisher and
lands. Speeds are over the settled last half of a phase. Three rounds per
robot, 6 of 6 passed.

| Robot | Climb 0.25 m/s | Forward | Sideways | Turn 0.3 rad/s | Command publisher lost | Landed |
|---|---:|---:|---:|---:|---|---|
| Skydio X2 | 0.250 | 1.000 of 1.0 m/s | 1.000 of 1.0 m/s | 0.300 | hovers in place | yes |
| Crazyflie 2 | 0.241 | 0.292 of 0.3 m/s | 0.292 of 0.3 m/s | 0.300 | hovers in place | yes |

- The Crazyflie brakes slowly: it still moves at 0.034 m/s a few seconds after
  the command ends.
- **The first Crazyflie flight failed** the cross-track limit (0.156 m against
  0.1 m) because the tail of the forward brake ran into the sideways phase. An
  acceleration feed-forward and a lagged reference fixed it. The limit was not
  changed, and the runs above are all after the fix.

`python3 table.py` prints every phase of every round.

## Speed tracking

`track_native.py` runs the same controllers without ROS: 2 s at zero command,
then 10 s of one command. Values are means over the last 5 s. 30 runs, no
falls ([data](results/tracking.txt)).

| Command | Adam Lite | Fourier N1 | Soccer kit |
|---|---:|---:|---:|
| none | 0.02 | 0.00 | 0.00 |
| forward 0.12 m/s | 0.09 | 0.11 | 0.12 |
| forward 0.25 m/s | 0.15 | 0.26 | 0.25 |
| forward 0.5 m/s | 0.32 | 0.51 | 0.35 (limit 0.35) |
| reverse 0.25 m/s | −0.12 | −0.23 | −0.25 |
| left 0.2 m/s | 0.06 | 0.13 | 0.20 |
| right 0.2 m/s | −0.12 | −0.09 | −0.20 |
| turn left 0.4 rad/s | 0.21 | 0.31 | 0.39 |
| turn right 0.4 rad/s | −0.18 | −0.34 | −0.39 |

**Adam Lite walks at about 60 to 70 % of the commanded speed and turns at about half.** The gains, scales and
observation order match the vendor's deploy script, so this looks like the
policy's own behaviour. The vendor's script was not run for comparison.

## Lab changes

Recorded in each profile's `locomotion.yaml`:

- The model's floor and lights are left out, because the selected world owns them.
- **Adam Lite:** thin decorative meshes are loaded with `inertia="shell"`, which
  current MuJoCo needs. The bodies keep their own inertias.
- **Robot soccer kit:** the 60 passive rollers get almost no friction and
  rotor inertia. The source model gives them the wheel motors' values, and the
  base then reaches about half the commanded speed.
- An operator command watchdog (0.5 s) and a latched fall stop are added. A
  drone that loses its commands hovers.

Every file carries a sha256, and the controllers refuse a changed one.

## Not done

- Walls, terrain, pushes, wind, SLAM and Nav2: not tested.
- Other simulators: the controllers need these MuJoCo models.
- The soccer kit's kicker is held, and it publishes no odometry.
- Raw logs: `/workspace/molar/robot_lab_runtime/r36-native-motion-20261223/`.
