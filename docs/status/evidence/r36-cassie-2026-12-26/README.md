# Cassie walks with a published policy (R3.6)

Round 1 of 3 is done; the rest is queued. Implemented, experimental. MuJoCo
Display only, flat floor.

`policy_agility_cassie` is the MuJoCo Menagerie model with Oregon State
University's apex policy (MIT licence). The policy drives the ten motors. It
reads the simulator's own pose and velocity without sensor error.

- **Screen:** three rounds. Commands use the operator's input path, and motion
  is the true base pose. The phases are standing, forward 0.12 m/s, neutral,
  reverse, turning 0.25 rad/s and loss of the command publisher. The table
  gives distances; the only pass rule is no fall and no fault.
- **Tracking:** ten commands without ROS, up to 1 m/s and 0.4 rad/s
  (`track_native.py`).

The policy steps at rate 1.5 instead of its default 1.0. The
[probes](step-rate/README.md) behind that choice are separate from these rounds.

## Reproduce

`run_screens.sh policy_agility_cassie` runs everything under the physics lock.
`table.py` prints the screen table.
