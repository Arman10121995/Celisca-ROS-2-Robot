# ToddlerBot 2XM walks with the 2XC's policy (R3.6)

Round 1 of 3 is done; the rest is queued. Implemented, experimental. MuJoCo
Display only, flat floor.

The project publishes no 2XM policy. The 2XM has the 2XC's links and pose, but
its right hip roll joint turns the other way, so the lab mirrors that joint. Without the
mirroring the robot fell in a hand-stepped probe.

- **Screen:** three rounds. Commands use the operator's input path, and motion
  is the true base pose. The phases are standing, forward 0.12 m/s, neutral,
  reverse, turning 0.25 rad/s and loss of the command publisher. The profile
  limits speed to 0.10 m/s. The only pass rule is no fall and no fault.
- **Tracking:** the same commands for the 2XM and the 2XC without ROS, with the
  tracker of the [December 24 round](../r36-last-walkers-2026-12-24/README.md).

## Pushes, hand-stepped

Horizontal pushes of 0.1 s on the base, from eight directions, in a separate
probe without ROS. The numbers are the runs out of eight that stayed up.

| Push | Robot | Standing | Walking | Turning |
|---|---|---:|---:|---:|
| 0.5 N·s | 2XM | 8 | 6 | 6 |
| 0.5 N·s | 2XC | 8 | 6 | 6 |
| 1.0 N·s | 2XM | 7 | 3 | 4 |
| 1.0 N·s | 2XC | 6 | 2 | 3 |
| 1.5 N·s | 2XM | 2 | 0 | 0 |
| 1.5 N·s | 2XC | 0 | 1 | 0 |
| 2.0 N·s | both | 0 | 0 | 0 |

The 2XM resists pushes about as well as the robot the policy was trained for.
Neither is robust.

## Reproduce

`run_screens.sh` runs everything under the physics lock. `table.py` prints the
screen table.
