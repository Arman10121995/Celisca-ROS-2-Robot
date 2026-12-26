# Multi-leg walking on uneven ground, four simulators (R10.6)

Not run yet; queued. Implemented, experimental. The criteria below were fixed
before the first run.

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

## Reproduce

`run_terrain.sh [mujoco pybullet gazebo isaac]` runs the cases under the physics
lock. `terrain_probe.py` drives one case. Output goes to
`/workspace/molar/robot_lab_runtime/r106-gait-terrain-20261226`.
