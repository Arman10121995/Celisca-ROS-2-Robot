# V10: State Lattice with a near-goal 2D fallback (December 1, 2026)

**Status: implemented, experimental. 14 of 15 goals were reached, up from
10 of 15 in the [November 28 round](../v10-more-planners-2026-11-28/README.md).**
The protocol is unchanged: Bumperbot in Gazebo nav_maze, Regulated Pure
Pursuit, seeds 11, 23, 37, 41 and 53 with three goals each, judged by
Gazebo truth with a 300 s limit per goal. The run is at revision 87023066
plus the change below.

## The change

On November 28, three lattice goals aborted 0.08–0.14 m from the goal. The
1 Hz replan from there found no valid path, because Nav2's diff-drive
primitives (5 cm, 0.5 m radius) cannot form a short path into the goal
heading.

`navigation.launch.py` now gives the lattice planner a second planner,
`NearGoal` (Smac 2D), and a tree of its own
(`lattice_navigation_w_replanning_and_recovery.xml`):

- Each replan tries the lattice first.
- If it fails and the robot is within Nav2's `GoalReached` distance
  (`goal_reached_tol`, 0.25 m), the 2D planner plans the rest. RPP then
  turns to the goal heading in place.
- Farther from the goal, a failed lattice replan fails as before and the
  recoveries run.

Only the default diff-drive tree changed. The MPPI arrival tree, the car
tree and the forward-arc tree are unchanged. Test:
`test_lattice_planner_falls_back_to_2d_near_the_goal`.

## Results ([report.md](report.md))

| State Lattice | Goals reached | Sim time median | Path median | Worst footprint clearance |
|---|---|---|---|---|
| November 28, no fallback | 10/15 (4 aborts, 1 timeout) | 56.2 s | 11.62 m | −0.020 m |
| December 1, near-goal fallback | **14/15** (1 abort) | 55.8 s | 11.24 m | −0.008 m |

- **The fallback took over five times, and nothing else intervened.**
  - The lattice failed five replans, on four goals: seed 11 goal 2, seed 23
    goal 0 (twice), seed 41 goal 2 and seed 53 goal 0. Goals are numbered
    from 0, as in the November 28 README.
  - Seed 23 goal 0 is one of the November 28 near-goal aborts (0.138 m off).
  - All four goals were reached, with no spin, wait or back-up behaviours.
    The robot was therefore within 0.25 m each time, and the 2D planner
    finished the approach.
- **The one abort is not a planning failure.** On seed 23 goal 2, at
  (−2.52, −4.62), RPP logged "collision ahead" and "Controller patience
  exceeded". The recoveries then ran and the goal ended with "Failed to
  make progress", 0.69 m off. No lattice replan failed on this goal.
  The lattice reached this goal on November 28, but Dijkstra failed it
  that day and DWB failed it on November 22.
- **Two goals passed this time without the fallback.** Seed 11 goal 1 had
  timed out on November 28 and now took 124 s. Seed 53 goal 1 had aborted
  1.17 m off and now took 61 s. Neither logged a lattice failure, so these
  two count as run-to-run variance, not as gains from the change.
- **The lattice's paths stay long.** Three goals took 172–239 s; the
  longest path was 46.6 m for a goal 8.5 m away. The lattice paths still
  come within one cell of a wall.

## Reproduce

```bash
docs/status/evidence/v10-lattice-fallback-2026-12-01/run_round.sh
python3 scripts/planner_comparison_report.py <run> --markdown report.md > report.json
```

Reports are in this folder; bags, launch logs and traces are on SSD under
`robot_lab_runtime/v10-lattice-fallback-20261201`. Hashes are in
`runtime-sha256.txt`. The first launch used a wrong method name
(`lattice_planner`) and stopped at launch; it is kept as
`v10-lattice-fallback-20261201-wrong-name`.
