# V1: vacuum jobs on four backends after the oomwoo contact fixes (November 28, 2026)

**Status: implemented, experimental. 15 of 15 screens passed.** The
MuJoCo office rooms job had frozen in four of five runs since November 21.
It now passes twice.

The round replays the November 10 start requests: the office rooms job, the
(2, 2) spot job, and the keep-out zone. It runs `oomwoo` in `small_house` on
Gazebo, MuJoCo, PyBullet and Isaac, then repeats the three MuJoCo jobs.

Each report is judged by `cleaning_screen` (`scripts/r9_3_support_matrix.py`):
- the job completed;
- at least 85 % of the target was cleaned;
- the robot is docked within 0.10 m and 10° by truth;
- no-go zones and virtual walls were respected along the truth trail.

| Backend | Rooms (office) | Spot | Keep-out zone |
|---|---|---|---|
| Gazebo | 94.4 %, docked 0.052 m | 91.2 %, 0.064 m | 97.0 %, 0.051 m |
| MuJoCo | 91.5 %, 0.034 m | 90.4 %, 0.048 m | 99.4 %, 0.011 m |
| MuJoCo repeat | 88.9 %, 0.023 m | 90.8 %, 0.047 m | 99.3 %, 0.023 m |
| PyBullet | 89.5 %, 0.017 m | 96.6 %, 0.049 m | 97.9 %, 0.026 m |
| Isaac | 95.4 %, 0.043 m | 91.6 %, 0.051 m | 99.4 %, 0.035 m |

Every dock heading error is within 4.3°. Reports are in `runs/` and
`runs/repeat/`.

## What held the robot

*Correction, December 23, 2026: the robot's description weighs 3.58 kg. The
MuJoCo import gave its empty base link 6.17 kg from the shapes' volume, so the
9.75 kg and the contact forces below describe that model, not the robot. Both
fixes stay, and the three jobs passed again at 3.58 kg
([P9 MuJoCo source mass](../p9-mujoco-source-mass-2026-12-23/README.md)).*

A temporary contact dump was added to the installed MuJoCo spawner copy,
then removed. It logged every robot contact whenever a command was active
and the base had not moved for 5 s, and periodically otherwise
(`diagnosis/*-contact-dumps.txt`). It found two causes, both in the
lab-authored oomwoo description.

1. **Casters level with the wheels.**
   - Both 12 mm casters reached exactly the wheels' contact plane, so a rigid
     base rested on four coplanar points.
   - MuJoCo mostly put the 9.75 kg robot on its casters: about 96 N on the
     casters against 0–9 N on the drive wheels, at times one wheel only.
   - The casters now stop 2 mm above that plane (`caster_clearance`, as on a
     vacuum with sprung drive wheels). With this change the wheels carry
     about 47 N each.
2. **A full-friction rim against the window wall.**
   - With casters raised, the rooms job still froze at x = 9.13 m. This is
     the place all earlier freezes shared (y varied from −0.01 to 2.84 m).
   - There the wall-following turn (0.19 m/s, 1.5 rad/s) pressed the body
     into the wall at x = 9.30 m, 2.4 cm up, at 23–31 N. One drive wheel
     lifted off the floor, so reversing only pivoted the robot into the
     wall.
   - The body and bumper now have mu 0.2, a plastic shell that slides along
     walls (`oomwoo_gazebo.xacro`). The MuJoCo import and Gazebo both read
     it.

Diagnosis runs, all MuJoCo rooms:

| Run | Description | Result |
|---|---|---|
| `run1`, `run2`, `run3` | Before the fixes | Froze at x = 9.13 (26 %, 92 %, 81 %) |
| `caster-clearance-run1` | Casters raised | Froze at x = 9.13 (90 %), wheel lifted against the wall |
| `shell-friction-run1` | Both fixes | Completed its paths at 67 %, then "Cannot find a way back to the dock" after four planner stalls near (7.5–7.8, 0.3–0.8). No physical jam. |

The 67 % run is kept. The two MuJoCo rooms runs of the round, also with
both fixes, completed and docked.

## Reproduce

```bash
docs/status/evidence/v1-vacuum-caster-shell-2026-11-28/run_round.sh
```

Logs, stores and launch logs are on SSD under
`robot_lab_runtime/v1-vacuum-caster-shell-20261128`, with the diagnosis runs
under `robot_lab_runtime/v1-vacuum-stuck-contacts-20261128`. Their hashes
are in `runtime-sha256.txt`.
