# V10: MPPI alone, and whether a goal latch helps it (December 6, 2026)

**Status: measured. The latch does not help MPPI and stays off (`mppi_goal_latch:=false`).**

- **Question.** The same day, `GoalLatchingRPP` fixed an RPP stall at the
  goal. Humble's controller server resets the goal checker on every 1 Hz
  replan (`../v2-goal-latch-2026-12-06/README.md`). MPPI's critics also
  switch to the final heading inside the goal checker's XY tolerance. Was
  the same reset behind MPPI's 7/15 in October?
- **Answer: no.** MPPI's failed goals never got inside the 0.07 m tolerance.
  It came to rest 0.07–0.18 m from the goal by estimate, with zero
  commands, until the progress checker aborted it.
- **Results** on the R7.7 protocol (Gazebo `nav_maze`, A* global, seeds 11,
  23, 37, 41 and 53, three goals each, a 0.07 m / 0.03 rad window), with no
  Arrival fallback:
  - stock MPPI alone: **10/15**, its first rerun since October's 7/15;
  - inside the goal-latching wrapper: **8/15**.

## The wrapper

`robot_lab_controller::GoalLatching` (`src/goal_latching_controller.cpp`)
gives any Nav2 controller `GoalLatchingRPP`'s latch.
- **Loading.** It loads the controller named by `FollowPath.inner_plugin`
  through pluginlib and configures it under the same name.
- **Why a wrapper, not a subclass.** MPPI's members are xtensor types built
  with MPPI's own compile options, which a subclass compiled here would not
  share.
- **The latch.** Once the robot has been inside the checker's XY tolerance,
  the controller sees the tolerance plus 0.15 m. MPPI's path critics then
  stand down and its goal-angle critic takes over. The checker's XY is
  re-latched every cycle.
- **Launch.** `mppi_goal_latch:=true` enables it; the default is false.

## Results (`latch/`, `stock/`)

Both ran with `arrival_controller:=false` (MPPI alone) at one revision.
`final_error` is measured at the end of each goal.

| Seed | Stock: outcome, estimate / truth (m) | Latch: outcome, estimate / truth (m) |
|---|---|---|
| 11 | ✗ 0.149/0.122 · ✓ 0.067/0.155 · ✓ 0.055/0.126 | ✗ 0.145/0.087 · ✗ 0.087/0.055 · ✗ 0.088/0.119 |
| 23 | ✓ 0.009/0.066 · ✓ 0.070/0.117 · ✓ 0.058/0.156 | ✗ 0.085/0.140 · ✓ 0.068/0.106 · ✓ 0.069/0.126 |
| 37 | ✓ 0.068/0.088 · ✓ 0.064/0.134 · ✗ 0.148/0.201 | ✗ 0.147/0.139 · ✓ 0.093/0.123 · ✓ 0.063/0.166 |
| 41 | ✗ 0.074/0.042 · ✓ 0.059/0.080 · ✓ 0.067/0.104 | ✗ 0.179/0.137 · ✓ 0.053/0.057 · ✓ 0.046/0.119 |
| 53 | ✗ 0.177/0.177 · ✓ 0.043/0.041 · ✓ 0.081/0.027 | ✗ 0.179/0.199 · ✓ 0.025/0.067 · ✓ 0.067/0.060 |
| **Total** | **10/15** | **8/15** |

- **When the latch engaged.** It engaged ("Goal position reached") on 8
  goals, all of which then succeeded. It never engaged on a failed goal,
  because none of them came within 0.07 m by estimate.
- **Seed 11, goal 0 (latched run).** MPPI stopped 0.016 m from the goal by
  truth and sent zero commands for 30 s. Gazebo's estimate was about 0.1 m
  off there, so by its own estimate MPPI was outside the tolerance.
- **Success outside 0.07 m by truth.** Several successes end more than
  0.07 m from the goal by truth (up to 0.166 m). Nav2 judges by estimate,
  and the estimate is about 0.1 m off in this maze. That is why R7.7
  reports truth.
- **Every failure is the same short stop.** It parked 0.07–0.18 m out by
  estimate, then a progress abort, spin, wait and back-up, and a second
  abort. That matches October's account, and it is why the Arrival fallback
  exists (15/15 on November 22).

## What this settles for V10

- **MPPI's own progress checker.** The roadmap item asked for one; Humble
  has one shared checker. The checker is not what fails: MPPI stops short
  of the window and stays there, and any checker would wait for it.
- **The fallback stays the remedy.** The Arrival fallback (RPP on the same
  path) remains how the lab finishes MPPI goals.
- **The latch stays available.** Its wrapper is generic and kept opt-in.

## Limits

- **One map, one robot, one backend.** Five seeds per variant; 10/15 against
  8/15 is within the spread of seeds.
- **No MPPI tuning was tried here.** October found that stronger goal
  critics made it worse.

## Reproduce

```bash
docs/status/evidence/v10-mppi-latch-2026-12-06/run_round.sh    # VARIANTS="latch stock" SEEDS="11 23 37 41 53"
```

Launch logs, bags and truth traces are on the SSD under
`robot_lab_runtime/v10-mppi-latch-20261206`. Their hashes are in
`runtime-sha256.txt`.
