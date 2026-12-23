# P9: MuJoCo robots at the mass their description authors (December 23, 2026)

**Status: implemented; before and after measured, missions repeated.**
54 robot profiles ran on MuJoCo at a mass their description does not give.
All 149 free-moving profiles now match their source within 5 g. Husky follows
its commands once its authored tyre friction is applied too, ANYmal walks
better, and ten cleaning and Nav2 missions plus a Husky mission pass. Two
policies do worse at the true mass: the A1 now sits on its forward-speed limit
(0.696 to 0.700, limit 0.70), and the Go2, which already failed the turn in
place, turns less.

## What was wrong

MuJoCo's URDF importer drops the inertia of the root link and of every link
fixed to it, because it merges them into the world. The spawner put back the
root link's own inertia only. A robot whose root is an empty `base_footprint`
then got a base weighed from its collision shapes at 1000 kg/m³. The importer
weighs a fixed link without `<inertial>` on a moving link the same way.

Separately, the lab ignored that Husky's description gives its tyres half the
grip along the axle (`mu1` 1.0, `mu2` 0.5). At the old, far too low mass this
went unnoticed. At the true mass it does not.

## What changed

- `mujoco_spawner` restores the welded inertia of the root and everything
  fixed to it (`urdf_inertia.fixed_root_inertial`), and gives a fixed link
  without an inertial on a moving link 1e-4 kg, the importer's lower bound
  (`urdf_inertia.mujoco_source_mass`). Both are now the default.
- The drive key `mujoco_preserve_fixed_root_inertia` keeps its strict form
  (`true`, refuse a description without inertia) and gains `false`, the old
  handling, for comparisons.
- A robot that declares `pybullet_anisotropic_wheel_friction` now gets that
  friction on MuJoCo too ([tire_friction.py](../../../../src/robot_lab_mujoco/python/robot_lab_mujoco/tire_friction.py)).
  Each step, after collision, a wheel contact's tangents are turned to the
  wheel's rolling and axle directions and the axle coefficient is scaled. Only
  Husky declares it. With equal ratios the step is identical to plain
  `mj_step`. It does not work with the RK4 integrator and refuses it.

## Scan

[`scripts/mujoco_mass_scan.py`](../../../../scripts/mujoco_mass_scan.py)
builds each profile both ways ([scan.json](scan.json)). 158 profiles: 155
import, of which 149 are free to move. Three Menagerie entries fail with
either handling (`menagerie_hello_robot_stretch`, `_stretch_3`,
`menagerie_pndbotics_adam_lite`). 58 differed from their source by more than
5 g; four of those already declared the fix, so 54 change. None differs now.

| Robot | Source, kg | Old handling, kg |
|---|---|---|
| Husky | 56.58 | 10.55 |
| ANYmal | 30.42 | 53.82 |
| PR2 | 265.0 | 148.0 |
| oomwoo | 3.58 | 9.75 |
| LabBot | 4.62 | 9.24 |
| Bumperbot | 1.07 | 2.18 |
| TurtleBot 3 Waffle, Waffle Pi | 1.55 | 0.06 |
| TurtleBot 3 Burger | 1.00 | 0.06 |
| TurtleBot 4 Standard | 5.39 | 2.80 |
| Lab tracked robots | 28.26 | 47.36 |
| Unitree Go2 | 16.18 | 12.90 |
| Unitree B2 | 69.14 | 53.29 |
| Unitree A1 | 12.78 | 13.36 |

## Before and after: wheels and tracks

Same build; "before" restores the old handling through
[inferred_mass](inferred_mass/sitecustomize.py). One run each
([round 1](results/round1)); yaw rates in rad/s.

| Check | Before | After |
|---|---|---|
| oomwoo arc, asked 0.5 | 0.458 | 0.481 |
| oomwoo spin, asked 1.0 | 0.947 | 0.975 |
| Mecanum strafe, m/s | 0.247 | 0.259 |
| LabBot arcs, asked ±0.5 | 0.463, −0.466 | 0.442, −0.424 |
| LabBot spin, asked 1.0 | 0.943 | 0.980 |
| TurtleBot 3 Burger arc, asked 0.5 | 0.490 | 0.448 |
| TurtleBot 3 Burger spin, asked 1.0 | 0.985 | 0.928 |
| TurtleBot 3 Waffle arc, asked 0.5 | 0.497 | 0.476 |

The three Ackermann-type cars, the four-wheel-steering car, both tracked
robots, both TurtleBot 4s and Bumperbot are essentially unchanged. The
tracked robots' uneven arcs (0.497 and −0.385) were there before. LabBot and
the TurtleBot 3s turn slightly less in arcs than they did.

**Husky** needed the tyre friction as well as the mass:

| Phase (asked vx m/s, yaw rad/s) | Old mass, 10.55 kg | True mass, no tyre friction | True mass and tyre friction, 3 runs |
|---|---|---|---|
| straight (0.4, 0) | 0.400, 0.000 | 0.401, 0.000 | 0.401, 0.000 in all |
| left arc (0.4, 0.5) | 0.338, 0.471 | 0.464, 0.350 | 0.340 to 0.341, 0.487 to 0.488 |
| right arc (0.4, -0.5) | 0.352, -0.425 | 0.294, -0.255 | 0.340 to 0.341, -0.465 to -0.466 |
| reverse left (-0.3, 0.3) | -0.290, 0.225 | -0.199, 0.034 | -0.278, 0.261 to 0.262 |
| tight left (0.3, 1.5) | 0.200, 0.959 | 0.430, 0.558 | 0.208 to 0.210, 0.985 to 0.991 |
| spin (0, 1.0) | -0.002, 1.011 | 0.276, 0.348 | -0.003 to 0.001, 0.997 to 0.998 |

The first two columns are one run each. The true mass alone made Husky drift
forward instead of spinning. With the tyre friction its description authors,
it follows the commands at least as closely as it did at the wrong mass,
except in reverse speed.

## Before and after: legs

Policies walk in `nav_empty`. The screen asks for at least 0.70 of the
commanded distance and yaw ([round 1](results/round1),
[follow-up](results/followup)).

| Policy | Runs, before / after | Forward before | Forward after | Turn before | Turn after |
|---|---|---|---|---|---|
| Unitree A1, 0.3 m/s | 3 / 3 | 0.715, 0.713, 0.714 | 0.700, 0.699, 0.696 | 0.967, 0.976, 0.977 | 0.967, 0.968, 0.959 |
| Unitree Go2, 0.3 m/s | 3 / 3 | 0.770, 0.770, 0.773 | 0.792, 0.791, 0.790 | 0.649, 0.558, 0.603 | 0.227, 0.184, 0.222 |
| Unitree B2, 0.5 m/s | 1 / 2 | 0.632 | 0.631, 0.641 | 0.991 | 0.984, 0.975 |

- **A1:** passed 3/3 before, 1/3 after. The loss is 2 % of its speed, but the
  limit stands and the profile no longer clears it reliably.
- **Go2:** failed the turn in place before and after, now by more. Isaac
  measures a weak turn as well (0.10). Arcs are unaffected (0.96 to 0.98 of
  the commanded yaw), and the Nav2 mission below passes.
- **B2:** failed the forward limit at both masses.
- **Go2-W:** essentially unchanged.

**ANYmal** (`anymal_walk_r2`), two runs each. It was trained at 53.8 kg and
walks better at its true 30.4 kg, so it was not retrained:

| Phase (asked vx m/s, yaw rad/s) | Before | After |
|---|---|---|
| straight (0.4, 0) | 0.308, 0.308 | 0.338, 0.336 |
| left arc (0.4, 0.5) | 0.311, 0.313; yaw 0.471, 0.471 | 0.338, 0.337; yaw 0.463, 0.461 |
| right arc (0.4, -0.5) | 0.189, 0.191; yaw -0.476, -0.478 | 0.301, 0.300; yaw -0.522, -0.524 |
| spin (0, 1.0) | yaw 0.966, 0.976 | yaw 0.969, 0.976 |
| strafe, sideways speed | 0.071, 0.054 | 0.316, 0.314 |

## Missions

One run each at the source mass ([results/missions](results/missions)). All
ten pass, and so does the Husky mission from the follow-up.

| oomwoo job | Coverage, time | Distance to dock |
|---|---|---|
| `rooms_office` | 90.3 %, 466 s | 0.042 m, 3.0° |
| `spot` | 91.0 %, 196 s | 0.043 m, 3.9° |
| `zone_keepout` | 99.3 %, 402 s | 0.044 m, 0.7° |

Nav2 missions: cancel, resume to goal A, then goal B near an obstacle. Errors
are by simulator truth.

| Robot, map | Goal A | Goal B |
|---|---|---|
| Bumperbot, `nav_obstacle` | 0.068 m, 1.4° | 0.076 m, 0.5° |
| Bumperbot, `nav_maze` | 0.024 m, 2.4° | 0.112 m, 0.8° |
| LabBot, `nav_obstacle` | 0.112 m, 0.3° | 0.058 m, 3.5° |
| LabBot, `nav_maze` | 0.146 m, 1.1° | 0.117 m, 2.9° |
| Husky, `nav_obstacle`, 0.6 m radius | 0.113 m, 1.0° | 0.128 m, 2.0° |
| A1, `nav_obstacle` | 0.056 m, 20.5° | 0.064 m, 11.9° |
| Go2, `nav_obstacle` | 0.082 m, 31.6° | 0.179 m, 20.4° |
| B2, `nav_obstacle`, 0.6 m radius | 0.134 m, 18.3° | 0.004 m, 4.2° |

Heading is not scored for the three legged robots, as in
[their earlier round](../v4-legged-nav-2026-11-22/README.md); the wheeled
robots must arrive within 15°.

## Limits

- Most cells are single runs.
- MuJoCo results measured before December 23 on the 54 changed profiles were
  taken at the old mass. They stay as recorded.
- `legged_training.py` builds its model the same way. Policies trained in the
  lab before December 23 on a changed profile (`anymal_walk_r2`) were trained
  at the old mass.

## Reproduce

[run_round.sh](run_round.sh), [run_missions.sh](run_missions.sh) and
[run_followup.sh](run_followup.sh). Tabulate a round with the PyBullet
round's [compare.py](../p9-pybullet-source-mass-2026-12-23/compare.py) `RUN_DIR`.
Each takes the physics lock per cell.
