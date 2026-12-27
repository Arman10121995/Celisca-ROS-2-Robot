# Cassie walks with a published policy (R3.6)

All three rounds passed: no fall and no fault. Experimental, MuJoCo Display
only, flat floor.

`policy_agility_cassie` is the MuJoCo Menagerie model with Oregon State
University's apex policy (MIT licence). The policy drives the ten motors. It
reads the simulator's own pose and velocity without sensor error.

- **Screen:** three rounds. Commands use the operator's input path, and motion
  is the true base pose. The phases are standing, forward 0.12 m/s, neutral,
  reverse, turning 0.25 rad/s and loss of the command publisher. The table
  gives distances; the only pass rule is no fall and no fault.
- **Tracking:** ten commands without ROS, up to 1 m/s and 0.4 rad/s
  (`track_native.py`).

## Screen

The rounds differ by at most 0.01 m and 0.01 rad per phase, so the table shows
round 3 ([reports](results/)).

| Phase | Forward (m) | Left (m) | Heading (rad) |
|---|---:|---:|---:|
| Standing | +0.07 | +0.16 | −0.01 |
| Forward 0.12 m/s | +0.73 | +0.15 | +0.01 |
| Neutral | +0.15 | +0.06 | 0.00 |
| Reverse | −0.45 | +0.21 | +0.03 |
| Turn 0.25 rad/s | −0.17 | +0.50 | +1.26 |
| Command publisher lost | +0.06 | +0.27 | +0.32 |

Cassie steps in place at zero speed and drifts to the left while it does.

## Tracking

Mean speeds over 12 s. Cassie stayed up in all ten runs
([output](results/tracking-policy_agility_cassie.txt)).

| Command | Measured |
|---|---|
| Stand | 0.01 m/s forward, 0.02 m/s left |
| Forward 0.12 / 0.25 / 0.5 / 1.0 m/s | 0.12 / 0.24 / 0.48 / 0.98 m/s |
| Reverse 0.25 m/s | 0.21 m/s |
| Turn +0.4 / −0.4 rad/s | +0.39 / −0.40 rad/s, with 0.14 / 0.07 m/s sideways drift |
| Forward 0.5 m/s and turn ±0.4 rad/s | 0.50 / 0.51 m/s and +0.39 / −0.41 rad/s |

The policy steps at rate 1.5 instead of its default 1.0. The
[probes](step-rate/README.md) behind that choice are separate from these rounds.

## Reproduce

`run_screens.sh policy_agility_cassie` runs everything under the physics lock.
`table.py` prints the screen table.
