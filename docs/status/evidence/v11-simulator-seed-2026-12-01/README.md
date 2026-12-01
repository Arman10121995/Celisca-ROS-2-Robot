# V11: the coordinator applies its job seed to the simulator (December 1, 2026)

**Status: implemented, experimental. The job seed now reaches Gazebo, and
both seeded jobs passed.** Until now the coordinator only recorded the
seed and exposed it to the workload. `seed_scope` said that simulator
seed application "needs its explicit contract".

## The contract (`apply_simulator_seed` in `concurrent_runner.py`)

- **Gazebo** (`simulated_robot.launch.py`, `simulator:=gazebo`, the launch
  default) gets `sim_seed:=<job seed>`. Gazebo's world copy then seeds its
  shared random generator before the sensor systems load
  ([R7 seed measurement](../r7-simulator-seed-2026-11-14/README.md)).
- **A command that already names a different `sim_seed`** is refused before
  launch. A run never records one seed while simulating with another.
- **MuJoCo, PyBullet and Isaac** are recorded as not applied. Their adapters
  publish exact sensors, so nothing in the simulator draws random numbers.
  A seeded disturbance there comes from the fault relay's scenario seed.
- **Other launches** (shared world, native extensions) are recorded as
  having no simulator seed contract.

The job's `run.json` carries the record as `simulator_seed`. The Nav2
workload's mission result now fills `simulator_seed_applied` from it; it
was always `null` before. Tests: `test_coordinator_seed_and_reset.py`.

## Live check

The November 22 Gazebo Nav2 job (`gazebo_alone.json`, seed 42) ran twice
through `robot-lab-concurrent` at revision 84be2d1a plus this change.

| Run | Seed record | Gazebo log | Mission | Goal errors (truth) |
|---|---|---|---|---|
| 1 | applied, `sim_seed:=42` | "simulation seed 42" | **pass** | 0.083 m 0.5° / 0.066 m 1.6° |
| 2 | applied, `sim_seed:=42` | "simulation seed 42" | **pass** | 0.051 m 0.6° / 0.032 m 0.3° |

Both runs loaded the same seeded world copy
(`robot_lab_world_54552c1b6051_nav_obstacle.world`) and cleaned up
completely. Their goal errors differ: the seed fixes Gazebo's sensor
noise, but thread scheduling and Nav2 timing still vary, as the R7
measurement already states. The seed makes the noise source repeatable,
not the whole trajectory.

## Reproduce

```bash
docs/status/evidence/v11-simulator-seed-2026-12-01/run_round.sh
```

`gazebo_N-run.json` are the coordinator's run records. Launch logs, telemetry
and mission traces are on SSD under
`robot_lab_runtime/v11-simulator-seed-20261201`, and their hashes are in
`runtime-sha256.txt`.
