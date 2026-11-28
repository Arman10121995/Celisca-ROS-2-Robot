# V10: four more global planners at one revision (November 28, 2026)

**Status: 30 of 30 trials ran; 77 of 90 goals were reached.** The four global
planners not in the [November 22 round](../v10-planner-comparisons-2026-11-22/README.md)
ran on the same R7.6 protocol. A* and Dijkstra were re-run in this round as
references at the same revision (20b3863a, installed build).

| Setting | Value |
|---|---|
| Robot, map, simulator | Bumperbot, nav_maze, Gazebo |
| Seeds | 11, 23, 37, 41, 53; three goals each, the same 15 goals for every method |
| Local controller | fixed `local_planning:=pure_pursuit` (Nav2 Regulated Pure Pursuit) |
| Measurement | Gazebo truth; per-goal limit 300 s |
| Order | seed by seed, methods interleaved, one physics-lock hold per trial |

## Results ([global/report.md](global/report.md))

| Planner | Goals reached | Sim time median | Path median | Worst footprint clearance |
|---|---|---|---|---|
| NavFn | **15/15** | 38.8 s | 6.76 m | 0.327 m |
| Voronoi (robot_lab) | **15/15** | 47.2 s | 8.57 m | 0.330 m |
| A* (Smac 2D), reference | **15/15** | 38.4 s | 6.77 m | 0.241 m |
| Dijkstra (robot_lab), reference | 14/15 | 37.6 s | 7.18 m | 0.280 m |
| Smac State Lattice | 10/15 | 56.2 s | 11.62 m | −0.020 m |
| Smac Hybrid-A* | 8/15 | 42.1 s | 8.81 m | 0.030 m |

Paired against A* on the goals both reached:

| Planner | Time | Path |
|---|---|---|
| NavFn | 1.00× | 0.99× |
| Dijkstra | 1.00× | 0.99× |
| Voronoi | 0.84× | 0.84× |
| State Lattice | 0.86× | 0.59× |
| Hybrid-A* | 0.95× | 0.77× |

Below 1 means A* took less time or a shorter path. Full ratios are in
`global/report.json`.

- **Voronoi** keeps the widest clearance (0.33 m). Its paths follow the
  maze's medial axis, about 1.2× longer than A*'s.
- **Dijkstra** passed 15/15 on November 22. This time it failed seed 23,
  goal 2, at (−2.52, −4.62): "Failed to make progress" 0.044 m from the
  goal. DWB failed the same goal in both earlier rounds.
- **Hybrid-A\*: 7 timeouts.** Each drove 55–70 m in 300 s for goals 3.6–9.9 m
  away, ending 0.65–1.57 m off; RPP logged "collision ahead" seven times in
  one trial.
  - Cause: the launch gives a differential-drive base the car search of
    `GLOBAL_PLANNER_EXTRA_PARAMS`, forward-only DUBIN with a 0.4 m
    minimum turning radius.
  - Reaching a goal heading in the maze then takes loops, and each 1 Hz
    replan from the new pose draws new ones. The robot circles.
  - The result measures this repo-default configuration, not Hybrid-A*
    with a turn-in-place model.
- **State Lattice: 4 aborts and 1 timeout.** It uses Nav2's diff-drive
  primitives (5 cm, 0.5 m turning radius).
  - Three aborts came 0.08–0.14 m from the goal. Replanning from there
    failed ("no valid path found"): the primitives cannot form a short
    path into the goal heading.
  - The fourth abort, seed 53 goal 1, ended 1.17 m off. The timeout, seed
    11 goal 1, is the RRT failure goal of the November 22 round.
  - Its paths were 1.7× A*'s, and one came within one cell of a wall
    (−0.02 m).

## Hybrid-A* with a turn-in-place radius ([hybrid-diff-radius/report.md](hybrid-diff-radius/report.md))

After the round, `navigation.launch.py` gives a differential-drive base a
0.15 m Hybrid-A* turning radius (`DIFF_HYBRID_TURNING_RADIUS`). The search
stays forward-only DUBIN, because RPP here does not reverse. On a diff base,
RPP's rotate-to-heading takes the tight bends. The same five seeds were then
re-run:

| Hybrid-A* | Goals reached | Sim time median | Path median | Worst clearance |
|---|---|---|---|---|
| Car search, 0.4 m (round above) | 8/15 | 42.1 s | 8.81 m | 0.030 m |
| Turn-in-place, 0.15 m | **15/15** | 33.5 s | 6.76 m | 0.021 m |

This run is a later revision than the round above, with only the radius
changed. Its paths still come within one cell of a wall.

## Remaining

- A lattice near-goal fallback: keep the last valid path when a replan
  near the goal fails.
- Live replays of recorded inputs.

## Reproduce

```bash
docs/status/evidence/v10-more-planners-2026-11-28/run_round.sh
python3 scripts/planner_comparison_report.py <run>/global --markdown report.md > report.json
```

Per-seed goal records and the report are under `global/`. Bags, launch logs
and traces are on SSD under `robot_lab_runtime/v10-more-planners-20261128`.
Their hashes are in `runtime-sha256.txt`.
