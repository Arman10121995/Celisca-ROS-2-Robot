# V2: Regulated Pure Pursuit keeps a reached goal position (December 6, 2026)

**Status: implemented, experimental.**

- **Problem.** On the morning of December 6, Isaac Bumperbot's goal B in
  `nav_dynamic` (seed 3) ended 0.063 m from the goal but 33° off. It
  swung back and forth through the goal heading for 70 s before Nav2's
  progress checker aborted it (`v2-actor-maps-2026-12-06/isaac-visible`).
- **Cause.** Two Nav2 Humble behaviours combine at the goal:
  1. **RPP's threshold.** Regulated Pure Pursuit turns to the goal heading
     only while the goal is within the goal checker's XY tolerance (0.07 m
     for Bumperbot). Just outside it, RPP turns to face the goal point,
     which is a few centimetres away, so its bearing swings as the
     estimate wobbles.
  2. **The checker reset.** The controller server resets the goal checker
     with every new path, and the behaviour tree replans at 1 Hz. The
     "stateful" checker therefore forgets within a second that XY was
     reached, and requires it again.

  Nav2 Jazzy's RPP has a `stateful` option for this; Humble's (1.1.20)
  does not.
- **Fix.** New controller plugin `robot_lab_controller::GoalLatchingRPP`,
  a subclass of Nav2's RPP. It is the default wherever RPP runs; with
  `rpp_goal_latch:=false` Nav2's RPP runs unchanged. Once the robot has been
  within the checker's XY tolerance of the current goal:
  - RPP is given the tolerance plus 0.15 m (`goal_latch_release`), so it
    keeps turning to the goal heading;
  - every control cycle re-latches the goal checker's XY;
  - the latch is released by a new goal, or when the robot is more than
    0.15 m outside the tolerance.

  The real checker still requires the goal heading.
- **Result.** With the final version, Bumperbot passed 7/7 missions:
  - `nav_obstacle` on Gazebo, MuJoCo, PyBullet and Isaac;
  - the Isaac `nav_dynamic` seed-3 cell three times.

  Every goal latched once and was declared reached, with no progress
  failure and no recovery. Labbot (PyBullet) and A1 (MuJoCo) also passed.

## How the fix was reached

Four variants on the same seven cells, kept as recorded.
- **Cells:** Bumperbot's mission (detour, cancel, resume A, near-obstacle
  goal B) on `nav_obstacle` seed 1 on four backends, plus Isaac
  `nav_dynamic` seed 3 three times (`3`, `3b`, `3c`).
- **Judge:** truth, within 0.30 m and 15°.

| Variant | What the plugin did | Passed | Progress failures (runs) |
|---|---|---|---|
| `latch/` | widened RPP's tolerance after reaching the position | 7/7 | 1 (Isaac seed 3, resume A) |
| `settle/` | also slowed the final turn near the heading | 6/7 | 3 (MuJoCo aborted, PyBullet recovered) |
| `sync/` | instead told the checker about XY once, when latching | 6/7 | 5 (Isaac 3c aborted) |
| **`relatch/`** | **re-latches the checker's XY every cycle** | **7/7** | **0** |
| `stock/` (`rpp_goal_latch:=false`) | Nav2's RPP, Isaac seed 3 only | 3/3 | 0 |

- **`latch/`.** In Isaac seed 3, resume A, the robot stopped 0.111 m from
  the goal by truth. It turned to within ±1.5° of the goal heading and then
  dithered there for 21 s until the progress checker aborted it.
- **`settle/`.** I first read that dither as overshoot from estimate lag,
  and slowed the final turn. MuJoCo then dithered the same way at 0.067 m
  (by truth) and the goal aborted.
- **`sync/`.** The robot sat within 0.5° of the heading (by estimate,
  inside the 1.7° window) and still was not declared done. That pointed to
  the checker's XY, not the heading: Humble's controller server calls
  `goal_checker->reset()` in `setPlannerPath()` on every replan. So telling
  the checker once was undone within a second.
- **`relatch/`.** Re-latching every cycle, after the reset and before the
  server's own check in the same cycle, removed every stall. The slowdown
  was taken out.

### Final version (`relatch/`)

| Backend, map, run | Resume A (truth, time) | Goal B (truth, time) |
|---|---|---|
| Gazebo, `nav_obstacle` 1 | 0.116 m, 0.8°, 22.9 s | 0.119 m, 0.5°, 22.2 s |
| MuJoCo, `nav_obstacle` 1 | 0.078 m, 1.5°, 25.7 s | 0.073 m, 1.3°, 27.2 s |
| PyBullet, `nav_obstacle` 1 | 0.109 m, 0.4°, 26.2 s | 0.103 m, 1.2°, 26.7 s |
| Isaac, `nav_obstacle` 1 | 0.113 m, 1.2°, 26.1 s | 0.092 m, 0.1°, 26.1 s |
| Isaac, `nav_dynamic` 3 | 0.110 m, 0.1°, 64.0 s | 0.015 m, 0.3°, 74.3 s |
| Isaac, `nav_dynamic` 3b | 0.137 m, 1.7°, 63.0 s | 0.038 m, 0.9°, 74.0 s |
| Isaac, `nav_dynamic` 3c | 0.134 m, 1.2°, 60.0 s | 0.032 m, 0.1°, 75.3 s |

- **Stock baseline.** On the Isaac seed-3 cell, stock RPP passed 3/3 at
  the same revision (resume A 67–88 s, goal B 82–94 s). The morning failure
  is intermittent. On that cell the latch was faster: resume A 60–64 s,
  goal B 74–75 s.

### Other robots (`robots/`)

| Robot, backend, map | Controller | Passed | Goal B (truth) |
|---|---|---|---|
| Labbot, PyBullet, `nav_obstacle` 1 | GoalLatchingRPP | **yes** | 0.047 m, 1.1° |
| A1, MuJoCo, `nav_obstacle` 1 (heading unchecked) | GoalLatchingRPP | **yes** | 0.050 m |
| MOLAR, Gazebo, CELISCA 1 | DWB, not affected | **yes** | 0.125 m, 6.7° |

The MOLAR run hit the November lethal start again on goal B, and the V8
behaviour-tree change from the same day recovered it: Spin refused, Wait,
BackUp, then success (`../v8-lethal-start-2026-12-06/README.md`).

## Limits

- **One seed per backend on `nav_obstacle`.** The Isaac stall is
  intermittent: stock RPP passed the same cell 3/3 today. The 7/7 with no
  progress failure, against 1–5 progress failures in the three other
  variants, is the evidence. It is not a pass rate.
- **Earlier comparisons.** The V10 local-planner comparisons measured
  Nav2's own RPP. Repeating them needs `rpp_goal_latch:=false`.
- **Release radius.** While latched, Nav2 declares success on heading
  alone, so a robot that has once been within the tolerance can end up to
  0.15 m outside it. This only happens by turning in place, since any
  translation releases the latch beyond that radius. No run ended outside
  its real tolerance by estimate.

## Reproduce

```bash
VARIANT=relatch CELLS="mujoco:nav_obstacle:1 gazebo:nav_obstacle:1 pybullet:nav_obstacle:1 isaac:nav_obstacle:1 \
  isaac:nav_dynamic:3 isaac:nav_dynamic:3b isaac:nav_dynamic:3c" docs/status/evidence/v2-goal-latch-2026-12-06/run_round.sh
VARIANT=stock EXTRA_ARGS=rpp_goal_latch:=false CELLS="isaac:nav_dynamic:3" docs/status/evidence/v2-goal-latch-2026-12-06/run_round.sh
```

The `latch/`, `settle/` and `sync/` variants ran earlier builds of the
plugin. They are kept as recorded, and the current source no longer
produces them. Launch logs, TF bags and truth traces are on the SSD under
`robot_lab_runtime/v2-goal-latch-20261206`. Their hashes are in
`runtime-sha256.txt`.
