# V7: a speed floor for the snake's approach (December 7, 2026)

**Status: implemented, experimental. The snake's saved-map goal passed 2 of 3
on MuJoCo, against 1 of 3 on December 6. Each pass ended within the
0.15 m / 0.15 rad contract, but forward and reverse shuffling still defeats
one run in three.**

## Change

`gait_pipeline.py`, serpentine robots only: Nav2's regulated pure pursuit
now has `min_approach_linear_velocity` and
`regulated_linear_scaling_min_speed` of 0.025 m/s. They were 0.005 m/s for
every gait robot.

At 0.005 m/s the serpenoid wave barely moves. On December 6 the snake
dithered near the goal until Nav2 aborted for lack of progress
([round](../v7-snake-localization-2026-12-06/README.md)). The wave follows
commands of a few centimetres per second
([speed round](../r107-snake-pybullet-2026-11-20/README.md)).

## Results (MuJoCo, `nav_empty`, goal 0.5 m ahead)

The protocol is the December 6 one: `qualify_gait_saved_map.py --robots
lab_snake`, judged by truth.

| Run | Result | End error by truth |
|---|---|---|
| floor-mujoco-1 | passed, Nav2 succeeded | 0.138 m, 0.021 rad |
| floor-mujoco-2 | passed, Nav2 succeeded | 0.125 m, 0.042 rad |
| floor-mujoco-3 | failed | Nav2 aborted after 401 s of simulation |

- **The failure.** In run 3 the snake shuffled forward and back between
  0.47 and 0.69 m from the goal for the whole run, at up to 0.06 m/s. This
  is the reversing at Reeds–Shepp cusps seen on December 6.
- **Precision of the passes.** They ended 0.125–0.138 m from the goal,
  farther than December 6's single pass (0.109 m). Nav2's 0.10 m checker
  accepted them on the estimate, about 0.03 m better than truth.

## Variant: fewer cusps (`cusp-mujoco-*`, reverted)

Smac's `change_penalty` (default 0) was set to 2 and `reverse_penalty` (default 2) to 3, on top of the floor.

| Run | Result | Closest approach | End |
|---|---|---|---|
| cusp-mujoco-1 | failed after 400 s | 0.000 m (drove through the goal) | 0.354 m |
| cusp-mujoco-2 | passed | — | 0.055 m, 0.001 rad |
| cusp-mujoco-3 | failed after 400 s | 0.043 m | 0.190 m |

With fewer reversals the snake reached the goal but did not stop on it:
1/3, so the penalties were reverted. Three runs per variant cannot separate
2/3 from 1/3 with confidence.

## Limits

- **One map, one goal, three runs.** MuJoCo only.
- **Still open.** Fine positioning: cusp shuffling with reversing allowed,
  overshoot without it. Forward-only planning (December 6) and cusp
  penalties (above) did no better.

## Reproduce

```bash
docs/status/evidence/v7-snake-approach-2026-12-07/run_round.sh
```

Reports: `floor-mujoco-*/report.json`. Logs are on the SSD under
`robot_lab_runtime/v7-snake-approach-20261207`; their hashes are in
`runtime-sha256.txt`.
