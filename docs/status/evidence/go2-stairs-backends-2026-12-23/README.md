# R5.2 / I13: the Go2 climbs and descends stairs on three simulators (December 23, 2026)

**Status: 15 of 15 new runs passed. The Go2 climbs five 18 cm steps, crosses the top and walks down again on MuJoCo,
Isaac and Gazebo.**

`go2_moe_cts` already climbed the 18 cm flight on MuJoCo
([its round](../go2-stairs-moe-cts-2026-12-23/README.md)). This round repeats the climb on Isaac and Gazebo, and adds a
course that also goes down the other side, on all three. Implemented, experimental; no physical qualification.

## The test

`scripts/screen_stairs.py` drives the Go2 along a line at 0.6 m/s and judges its true pose. The policy receives nothing
about the stairs.

| Course | Map | Pass when |
|---|---|---|
| Deck | `terrain_stairs`: five 18 cm steps up, then a deck | all five steps climbed, no fall, standing on the deck at 40 s |
| Over | `terrain_stairs_over`: five 18 cm steps up, a 1.1 m top, five down | the same climb, then back at floor height, no fall, standing at 50 s |

`terrain_stairs_over` has no 2D map, so it runs with `mode:=slam`; the deck runs use `mode:=loc`.

## Results

| Simulator | Course | Passed | Highest rise, m | Lowest upright | Reached the stop, s | End height, m |
|---|---|---|---|---|---|---|
| MuJoCo | Deck | 12/12 in [the earlier round](../go2-stairs-moe-cts-2026-12-23/README.md) | | | | |
| MuJoCo | Over | 3/3 | 0.92 / 0.92 / 0.92 | 0.88 / 0.86 / 0.87 | 25.4 / 25.3 / 25.4 | -0.002 / -0.002 / -0.003 |
| Isaac | Deck | 3/3 | 0.91 / 0.91 / 0.92 | 0.87 / 0.90 / 0.89 | 15.0 / 14.9 / 14.9 |  |
| Isaac | Over | 3/3 | 0.91 / 0.91 / 0.91 | 0.88 / 0.87 / 0.90 | 24.8 / 24.8 / 24.7 | 0.003 / 0.003 / 0.003 |
| Gazebo | Deck | 3/3 | 0.91 / 0.91 / 0.92 | 0.88 / 0.88 / 0.89 | 14.9 / 14.9 / 14.9 |  |
| Gazebo | Over | 3/3 | 0.92 / 0.92 / 0.91 | 0.87 / 0.87 / 0.87 | 24.5 / 24.7 / 24.7 | 0.004 / 0.006 / 0.005 |

"Lowest upright" is the vertical part of the robot's up axis: 1 is level.

**Effort and contact.** In the three MuJoCo runs a calf joint reached the policy's 23.4 N·m limit each time, and each
foot was on the ground for 74-84 % of the run, standing included. On Gazebo the highest reported effort was a rear calf
at 26.0 to 29.4 N·m: that launch does not hold joints to the policy's 23.4 N·m, so the Gazebo runs had slightly more
torque available. Isaac reports neither value.

## Limits

- One speed, one flight height, one heading and one start pose, three runs each: this shows repeatability, not
  robustness to another approach.
- Steps are 18 cm high with the lab's contact friction; the robot carries no payload.
- Foot contact was recorded on MuJoCo only, and joint effort on MuJoCo and Gazebo.

## Files

- `run_case.sh`, `run_round.sh`, `progress.txt`.
- `results/`: one file per run, with its trace.
- Logs: `/workspace/molar/robot_lab_runtime/go2-stairs-backends-20261223/`.

Every run took the physics lock.
