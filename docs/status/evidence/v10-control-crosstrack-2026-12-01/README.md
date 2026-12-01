# V10: the Gazebo control round's cross-track rise, split by source (December 1, 2026)

**Status: the rise is real but small, and it is not in the plans, the
sensor rates or the average localization error.** On November 22 all six
`control:=` trackers repeated October's 15/15 on the Gazebo nav_maze
protocol, with cross-track error 3–14 % higher
([round](../v10-control-comparison-2026-11-22/README.md)).

`compare_rounds.py` reads every controller × seed bag of both rounds, 30
pairs. Both bags were recorded with the same topics. For each pair it
computes:
- cross-track RMS to the latest plan, using the round's own
  `path_tracking_error` code;
- AMCL-vs-truth position error;
- plan turning per metre;
- `/cmd_vel` and truth rates per simulated second.

| Controller | Cross-track (Oct → Nov) | AMCL error vs truth | Plan turning (rad/m) | Command rate (Hz) |
|---|---|---|---|---|
| backstepping | 5.22 → 5.82 cm | 7.22 → 7.87 cm | 0.392 → 0.391 | 17.0 → 16.9 |
| feedback linearization | 5.98 → 6.80 | 8.54 → 7.15 | 0.395 → 0.389 | 16.9 → 16.9 |
| LQR | 5.63 → 6.38 | 7.74 → 8.30 | 0.393 → 0.361 | 16.9 → 16.8 |
| MPC | 5.41 → 6.71 | 8.21 → 8.71 | 0.376 → 0.359 | 16.2 → 15.5 |
| NMPC | 6.13 → 7.17 | 8.60 → 8.42 | 0.376 → 0.387 | 14.4 → 13.4 |
| PID | 6.84 → 6.67 | 8.34 → 8.35 | 0.373 → 0.371 | 16.9 → 16.8 |

Each value is the median over five seeds. Truth arrived at 50 Hz in every
trial of both rounds.

## What the pairs show

- **The rise is small but systematic.** Over the 30 paired trials the mean
  cross-track change is +0.44 cm (SD 0.74, paired t = 3.3), and
  cross-track rose in 22 of 30. The seed-to-seed spread within one round
  is 0.8–1.4 cm.
- **The plans did not change.** Turning per metre of plan is the same
  within a few percent, and both rounds tracked A* plans of the same
  shape.
- **The command rate fell only for the two optimizers.** MPC dropped
  0.7 Hz and NMPC 1.0 Hz, which fits their larger rises (+1.3 and
  +1.0 cm). The other controllers kept 16.8–17.0 Hz.
- **Localization error did not rise on average and does not explain it.**
  AMCL's error against truth is 7–9 cm in both rounds, larger than the
  cross-track figure itself. Cross-track is measured from truth to a plan
  in AMCL's map frame, so that error is part of every value. Its change
  correlates only weakly with the cross-track change (r = 0.28).
- **The rise depends on the seed.** Averaged over controllers, it was
  +0.88 cm on seed 53 and +0.71 on seed 23, but −0.03 on seed 41.

## Not separated

Between October 13 and November 22, several commits touched
`navigation.launch.py` and the shared Nav2 configuration: car,
forward-arc, MPPI arrival and holonomic changes. Each is scoped to other
motion models, but none was bisected. A bisect needs an October-revision
build beside the current one. That is left open, because the effect is
small and the controllers' ranking held.

## Reproduce

```bash
source /opt/ros/humble/setup.bash
python3 docs/status/evidence/v10-control-crosstrack-2026-12-01/compare_rounds.py \
  robot_lab_runtime/claude-control-cmp robot_lab_runtime/v10-control-cmp-20261122 --out compare.json
```

`compare.json` holds every trial's values; the bags of both rounds are on
SSD.
