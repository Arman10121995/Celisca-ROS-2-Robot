# V7: why the snake stopped short of its goals, and what changed (December 6, 2026)

**Status: implemented, experimental; snake navigation still not reliable.**
Three causes behind `lab_snake` missing its saved-map goals on MuJoCo were
found and fixed:
- AMCL started at the spawn pose after the snake had crept 0.03–0.10 m;
- the wave's joint targets jumped when the command changed sign;
- Nav2's goal checker was tighter than the snake can position.

With all three fixes the MuJoCo goal passed 1 of 3 runs. The remaining
failures come from the snake's slow, lagging speed response near the goal,
with either planner tried. The legged gait robots are unaffected.

The protocol is `scripts/qualify_gait_saved_map.py --robots lab_snake`: map
`nav_empty` on the snake, save the map, relaunch on it and send a goal
0.5 m ahead, judged by truth (0.15 m and 0.15 rad, settled for 1 s). The
[November 20 receipt](../r107-snake-pybullet-2026-11-20/README.md) left it
"not passed": Nav2 reported success 0.17–0.22 m short by truth, and the
estimate was suspected.

## Diagnosis

`side_recorder.py` finds the coordinator's navigation launch, reads its ROS
domain and records `/gait/odometry`, AMCL, `/tf` and truth (`mujoco-1.bag`).

- **Odometry is accurate.** It moved the snake 0.609 m where truth says
  0.605 m.
- **AMCL started in the wrong place.** While its wave settled after arming,
  the snake crept 0.103 m backwards (odometry and truth agree). AMCL was
  then initialized at the saved map's odometry origin, the spawn pose, so
  it started 0.10 m ahead of truth. In `nav_empty` only far walls are in
  view, and they never corrected the along-track offset. Nav2 stopped that
  much short.
- That baseline run passed narrowly, 0.133 m from the goal.

## Changes

1. **`gait_initial_pose.py`** (all gait robots). When AMCL first reports a
   pose, the node sends `/initialpose` as the configured odometry origin
   composed with the current `odom → base` transform, then exits. It
   corrected 0.031–0.103 m on the snake and 0.000 m on the hexapod, octopod
   and centipede, which do not move before AMCL starts.
2. **A continuous serpenoid wave** (`serpentine_model.py`).
   - A reverse command used to flip the sign of the wave's phase term. When
     RPP sent a tiny reverse command near a goal, every joint target jumped
     at once (for example −0.09 → +0.05 rad).
   - The burst drove the snake 0.19 m past the goal at 0.045 m/s after
     Nav2 had reported arrival (`initial-pose-only/fix-mujoco-1`), and the
     workload never saw it settle.
   - Reverse travel now runs the same wave's phase backwards, so the shape
     changes continuously through zero speed. A small reverse command
     (under 10 % of top speed) keeps the forward yaw bias.
3. **Goal checker 0.10 m / 0.12 rad** (was 0.04 m / 0.08 rad), inside the
   0.15 m / 0.15 rad contract.
   - With the wave fixed, the snake reached 0.064 m from the goal by truth,
     but its estimate was not within 0.04 m.
   - At its 0.005 m/s approach command the snake barely moves. It dithered
     until "Failed to make progress", then a spin recovery carried it away
     (`wave-fix-tolerance-0.04/`, 0/2).

## Results (MuJoCo, `nav_empty`, goal 0.5 m ahead)

| Variant | Runs | Passed | End error of passes | Failures |
|---|---|---|---|---|
| Before any change (`mujoco-1`) | 1 | 1 | 0.133 m | — |
| Initial pose only (`initial-pose-only/`) | 2 | 1 | 0.101 m | coasted 0.18 m past after a target jump |
| + continuous wave, checker 0.04 m (`wave-fix-tolerance-0.04/`) | 2 | 0 | — | dithered 0.064 m away, then progress abort |
| + checker 0.10 m, Reeds–Shepp (committed, `reeds-shepp/`) | 3 | 1 | 0.109 m | forward/reverse shuffling near cusps, progress abort |
| + forward-only DUBIN instead (`forward-only/`, reverted) | 3 | 1 | 0.095 m | drove past beside the goal, no forward path back |

- **Committed configuration.** The planner allows reversing (Reeds–Shepp,
  2 m minimum turning radius). Once reverse commands really drive the wave
  backwards, RPP flips between forward and reverse near a cusp, and the
  snake shuffled for up to 250 s.
- **Forward-only** did no better: the snake ran at about 0.1 m/s, passed
  0.09–0.1 m beside the goal turning, and then the 2 m radius left no
  forward path back. It was reverted.
- **Every pass ended within 0.11 m.** The fixes remove the earlier
  systematic 0.10–0.21 m shortfall. What remains is fine positioning: the
  wave responds to speed changes over seconds, and its slowest commands
  barely move it.

### Legged gait robots (same pipeline, `wave-fix-tolerance-0.04/fix-legged-mujoco`)

The initial-pose node corrected nothing for these robots (0.000 m). The
wave and checker changes apply to the snake only.

| Robot | Result | November 20 |
|---|---|---|
| hexapod_ros2 | pass, 0.110 m | pass, 0.098 m |
| lab_octopod | pass, 0.052 m | pass, 0.083 m |
| lab_centipede | Nav2 succeeded, truth 0.155 m and 9.9° off; never settled inside the contract | pass, 0.110 m |

The centipede's miss is not from these changes; it ran with no correction.

### PyBullet

The snake's map acquisition failed again (`wave-fix-tolerance-0.04/fix-pybullet-1`),
so no navigation ran. The November 20 PyBullet odometry issues remain.

## A process fault in this round

The side recorder of the PyBullet run never found a navigation launch,
because mapping had failed. It kept the inherited physics-lock descriptor,
which held up the next run for about 50 minutes until it was killed. The
scripts now stop the recorder when the qualifier ends.

## Limits

- One map and a single goal shape; few runs per variant.
- Snake fine positioning near goals remains open: a speed-aware approach, or
  a goal pose its curvature limit can reach.

## Reproduce

```bash
docs/status/evidence/v7-snake-localization-2026-12-06/run_diagnosis.sh   # baseline with the side recorder
docs/status/evidence/v7-snake-localization-2026-12-06/run_final.sh       # committed configuration, three runs
```

`run_fix.sh` reproduces the variant folders (the comment in each script
names the configuration). Reports are here. Coordinator runs, bags and logs
are on SSD under `robot_lab_runtime/v7-snake-localization-20261206`, and
their hashes are in `runtime-sha256.txt`.
