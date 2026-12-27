# ToddlerBot 2XM walks with the 2XC's policy (R3.6)

All three rounds passed: no fall and no fault. Experimental, MuJoCo Display
only, flat floor.

The project publishes no 2XM policy. The 2XM has the 2XC's links and pose, but
its right hip roll joint turns the other way, so the lab mirrors that joint. Without the
mirroring the robot fell in a hand-stepped probe.

- **Screen:** three rounds. Commands use the operator's input path, and motion
  is the true base pose. The phases are standing, forward 0.12 m/s, neutral,
  reverse, turning 0.25 rad/s and loss of the command publisher. The profile
  limits speed to 0.10 m/s. The only pass rule is no fall and no fault.
- **Tracking:** the same commands for the 2XM and the 2XC without ROS, with the
  tracker of the [December 24 round](../r36-last-walkers-2026-12-24/README.md).

## Screen

The rounds differ by at most 0.01 m and 0.03 rad, so the table shows round 3 ([reports](results/)).

| Phase | Forward (m) | Left (m) | Heading (rad) |
|---|---:|---:|---:|
| Standing | +0.03 | +0.02 | −0.03 |
| Forward | +0.47 | −0.18 | −0.71 |
| Neutral | +0.03 | −0.02 | +0.02 |
| Reverse | −0.36 | 0.00 | +0.42 |
| Turn | +0.16 | +0.20 | +0.82 |
| Command publisher lost | +0.04 | +0.04 | +0.04 |

## Tracking

The 2XM follows commands about as well as the 2XC, and has the same faults.

| Command | 2XM | 2XC |
|---|---|---|
| Forward 0.05 m/s | 0.064 | 0.066 |
| Forward 0.10 m/s | 0.084 | 0.088 |
| Reverse 0.10 m/s | 0.065 | 0.067 |
| Left 0.05 m/s | 0.024 | 0.019 |
| Right 0.05 m/s | 0.012 | 0.017 |
| Turn +0.4 rad/s | +0.292 | +0.299 |
| Turn −0.4 rad/s | −0.438 | −0.449 |
| Turn +1.0 rad/s | +0.464 | +0.469 |
| Turn −1.0 rad/s | −0.616 | −0.619 |

- It curves to the right while walking forward, by 0.09 to 0.15 rad/s.
- It creeps forward at about 0.035 m/s while turning.
- It moves sideways at less than half the commanded speed.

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
