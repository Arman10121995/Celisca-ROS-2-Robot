# V4: the forward-arc recovery backs away from walls (December 3, 2026)

**Status: implemented, experimental. Go2 passed 12/12 forward-arc missions
on Gazebo, MuJoCo and Isaac, against 6/9 on November 22.** That includes
Gazebo seed 1, which aborted both goals on 11-22 and again this morning.
B2 on MuJoCo now reaches goal B in all three seeds, but still misses the
0.30 m end limit (0/3).

## The failure

On 11-22 Gazebo Go2 seed 1 stopped after the cancel at (−6.84, −8.02),
beside the south wall and facing away from goal A, inside the global
costmap's lethal zone. Every
replan then failed with "Starting point in lethal space", and both goals
aborted ([11-22 round](../v4-legged-nav-2026-11-22/README.md)).

The forward-arc tree (`forward_navigation_w_replanning_and_recovery.xml`,
used by robots that cannot turn on the spot) only cleared the local
costmap and waited. Go2 can neither spin nor creep backwards slowly, so
nothing moved it.

## What was tried

1. **A forward step** (Nav2 `DriveOnHeading`, 0.3 m), in `forward-step/`.
   Gazebo seed 1 reproduced the 11-22 failure exactly: the robot ended 0.40 m
   from a wall cell, facing it. Every step was refused ("Collision Ahead",
   because the wall was ahead), and both goals aborted. MuJoCo seed 1 passed.
2. **A custom escape behaviour** (`robot_lab_navigation/EscapeOnHeading`, a
   C++ behaviour-server plugin). It worked like `DriveOnHeading`, except
   that it did not check the first 0.1 m when the start pose was already in
   collision. The tree backed away 0.3 m, else stepped forward 0.3 m.
   - The first launch named the plugin wrongly and the behaviour server
     failed; that one run is in `plugin-not-loaded/`.
   - Fixed, the round gave Go2 **9/9** on Gazebo, MuJoCo and Isaac, and the
     Bumperbot smoke run passed.
   - The escape ran in Gazebo seeds 1 and 2, both times backing away after
     a failed plan, and the next plan succeeded. Its special case never
     triggered: no run logged a start pose in collision.
3. **A probe of that special case** (`escape_probe.py`). In MuJoCo,
   Bumperbot was spawned 7 mm from the south wall, facing it. The local
   costmap's footprint was then enlarged to 0.2 m, so it overlapped the
   wall by about 7 cm.
   - Nav2's own `BackUp` still moved the robot 0.32 m away.
   - A forward step was refused.
   - The reason: Nav2's obstacle layer clears every cell under the footprint
     (`footprint_clearing_enabled`, default true). The behaviours' start
     pose therefore never counts as in collision.
   - The plugin's extra case is not needed in this configuration, so it was
     removed.
   - The spawn-only probe (`escape_probe_spawn_only.json`) shows the same:
     at the 0.12 m footprint, `BackUp` moved 0.32 m.

So the 11-22 failure had two causes:
- the planner's lethal start, from the global costmap's static layer;
- a recovery with no way to move backwards.

## The change

The forward-arc tree now clears the local costmap, then backs away 0.3 m
at 0.25 m/s (Nav2 `BackUp`). If that is refused, it walks forward 0.3 m
(`DriveOnHeading`); otherwise it just waits. It then waits 2 s and replans,
with two retries (was one). The car tree already does the same. Go2 walks
backwards at 0.25 m/s: every back-up here completed.

In this round the custom behaviour issued the same commands as Nav2's
`BackUp` and `DriveOnHeading` (constant speed, the same collision checks),
because the start pose was never in collision. Its runs therefore stand for
the committed tree. `backup-tree/` confirms this with the committed tree
itself.

## Results

| Cell | Before (11-22) | Escape round | Committed tree (`backup-tree/`) |
|---|---|---|---|
| Go2 Gazebo | 2/3 (seed 1 aborted in lethal) | **3/3** | **3/3** |
| Go2 MuJoCo | 2/3 (seed 2 goal B no path) | **3/3** | — |
| Go2 Isaac | 2/3 (seed 3 goal B no path) | **3/3** | — |
| B2 MuJoCo (0.30 m judge) | 0/3 (goal B no path ×3) | — | 0/3 |
| Bumperbot MuJoCo (smoke) | — | 1/1 | — |

- **Go2.** Goal errors by truth were 0.024–0.23 m. A recovery ran in 3 of
  the 12 runs, all on Gazebo: one back-up each after a failed plan.
- **No recovery in the other 9.** MuJoCo seed 2 and Isaac seed 3 passed
  goal B without one, so the 11-22 "no path" draws did not recur. Their
  change is not attributed to this tree.
- **B2.** All three goal B attempts now succeed in Nav2. Two goals ended
  outside the judge radius: resume A seed 1 at 0.323 m, and goal B seed 2
  at 0.416 m. Nav2 stops within 0.25 m of its estimate, and the estimate
  was at least 0.08 and 0.17 m off truth there. On seed 3, resume A aborted 1.69 m short after
  three back-ups. B2's end accuracy remains open.

## Limits

- One map, three seeds per cell. The Gazebo seed 1 lethal stop did not
  recur in the escape or backup-tree runs, so the back-up was not exercised
  in that exact pose. It was exercised after failed plans.
- A robot facing away from a wall with the wall behind it falls through to
  the forward step, as on the car tree.

## Reproduce

```bash
docs/status/evidence/v4-escape-recovery-2026-12-03/run_round.sh        # Go2 x 3 backends x 3 seeds + Bumperbot smoke
docs/status/evidence/v4-escape-recovery-2026-12-03/run_backup_tree.sh  # Go2 Gazebo + B2 MuJoCo, committed tree
ROS_DOMAIN_ID=117 python3 docs/status/evidence/v4-escape-recovery-2026-12-03/escape_probe.py <out.json> <launch.log>
```

Reports are here, in the folders named above. Launch logs, TF bags and
traces are on SSD under `robot_lab_runtime/v4-escape-recovery-20261203`,
and their hashes are in `runtime-sha256.txt`.
