# V8: MOLAR's goal-B "lethal start" on CELISCA, reproduced and fixed (December 6, 2026)

**Status: implemented, experimental.**

- **Cause.** On November 15 and 22, goal B of the CELISCA Nav2 mission
  aborted once each with "Starting point in lethal space". MOLAR had stopped
  beside a pillar corner while turning into a 1.2 m gap. Its AMCL estimate
  was 0.09 m towards the corner, inside the footprint's 0.31 m inscribed
  radius, so the planner refused to plan. The recovery's first step, Spin,
  then refused to turn ("Collision Ahead"). It was the first step of a strict
  sequence, so the refusal ended the goal.
- **Fix.** In the shared spin trees (`simple_`, `arrival_` and
  `lattice_navigation_w_replanning_and_recovery.xml`), a refused move no
  longer ends the recovery. The robot spins if it can, waits, then backs
  0.3 m away; if that is blocked too, it drives 0.2 m forward. The car and
  forward-arc trees already recover this way (November 15, December 3).
- **Before.** The failure reproduced on its first attempt: the goal failed
  1.5 s after it was sent (1 run).
- **After.** The reproduction passed **3/3**. Each run backed up and replanned,
  then reached goal B within 0.06–0.16 m by truth.
- **Full mission.** The CELISCA mission (seeds 1–3) passed **3/3** (a fourth run later recovered from a natural lethal start), and
  Bumperbot's `nav_obstacle` mission, which uses the same tree, passed on
  Gazebo and MuJoCo.

## Finding the cause

The November 22 failure (`v8-molar-repeats-2026-11-22`, run 1), from its
truth trace and launch log:

- Goal A ended at (−4.47, −3.69). Goal B, (−0.73, −1.83), lies through a
  1.2 m gap whose left wall ends in a corner at (−4.78, −2.68).
- Runs 2 and 3 drove straight through the gap. In run 1, at 56.4 s, the
  robot stopped 0.39 m from the corner, by truth, and turned on the spot
  from 41° to 105° to follow a replanned path north.
- AMCL put the robot at (−4.51, −2.83), 0.09 m towards the corner. Its
  costmap cell is 0.292 m from the wall cell, inside the inscribed radius
  (0.31 m, the half-width of the 0.62 m body). The truth cell is 0.391 m
  away.
- Smac 2D threw "Starting point in lethal space".
- The recovery's Spin refused after turning briefly ("Collision Ahead"). The
  tree ran `Spin → Wait → BackUp` as a strict sequence with one retry, so the
  goal aborted without ever backing up.

The end-of-route localization error does not separate the failed run from
the two that passed (November 22). What matters is where the error points
when the robot stops beside the corner.

## Reproduction (`run_round.sh`)

- MOLAR is spawned at run 1's truth pose, (−4.465, −2.909, 105.35°).
- AMCL starts at run 1's estimate, (−4.509, −2.829, 110.23°).
- Goal B is sent with the mission's heading rule (25.6°, along the line from
  goal A) by `scripts/sim_nav_goals.py --goal X Y --start X Y`.
- It is judged by truth, as the mission is: within 0.30 m and 15°, settled.
- Gazebo only, like the original failure.

| Variant | Runs | Outcome | Truth error at goal B | Recovery events |
|---|---|---|---|---|
| `before/` (old tree) | 1 | **aborted** after 1.5 s | (did not move) | lethal start, Spin refused, goal failed |
| `after/` (new tree) | 3 | **3/3 succeeded** in 63–73 s | 0.159 / 0.058 / 0.074 m, ≤ 7.2° | lethal start, Spin refused, Wait, BackUp, replan, reached |

- The before run is a single run, but it is deterministic: the first plan
  fails because the start cell is inside the inscribed radius.
- `min_footprint_clearance_m` is negative in every run (−0.10 to −0.19 m).
  It treats MOLAR as its 0.49 m circumscribed circle, not the real
  rectangle, and the start pose itself scores −0.099 m.
- `*.events.txt` lists the planner and behaviour messages of each run.

## Full mission and regression (`run_missions.sh`, `missions/`)

The November 22 protocol, on the new tree:
- route A with a detour;
- cancel, then resume A;
- near-obstacle goal B;
- each goal judged by truth, within 0.30 m and 15°.

| Robot, backend, map | Seeds | Passed | Goal B truth error |
|---|---|---|---|
| MOLAR, Gazebo, `celisca_floor_1_detailed` | 1, 2, 3 | **3/3** | 0.066 / 0.045 / 0.147 m |
| Bumperbot, Gazebo, `nav_obstacle` | 1 | **1/1** | 0.075 m |
| Bumperbot, MuJoCo, `nav_obstacle` | 1 | **1/1** | 0.070 m |

None of these runs hit a lethal start, so their recovery never ran. They
show that the tree change does not affect normal runs. Only the reproduction
exercises the new path.

**Later the same day** (`../v2-goal-latch-2026-12-06/robots/`), another
CELISCA mission (seed 1) hit the lethal start on goal B naturally. The new
tree recovered it: Spin refused, Wait, BackUp, replan, and goal B succeeded
0.125 m and 6.7° from target by truth.

## Limits

- **The robot still stops beside the corner.** The fix recovers once it
  does; it does not prevent the stop. Paths through the gap still pass
  0.4 m from the corner, and a 0.09 m estimate error still puts the start
  inside the inscribed radius.
- **One retry.** The spin trees keep one retry. If a robot gets stuck
  again after the back-up, the goal still aborts.
- **One backend for MOLAR.** The CELISCA mission and the reproduction ran
  on Gazebo only.

## Reproduce

```bash
VARIANT=after docs/status/evidence/v8-lethal-start-2026-12-06/run_round.sh   # CELLS="gazebo:1 gazebo:2 gazebo:3"
docs/status/evidence/v8-lethal-start-2026-12-06/run_missions.sh
```

Launch logs, TF bags and truth traces are on the SSD under
`robot_lab_runtime/v8-lethal-start-20261206`. Their hashes are in
`runtime-sha256.txt`.
