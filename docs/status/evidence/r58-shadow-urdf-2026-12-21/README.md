# R5.8 Shadow Hand on the URDF backends (2026-12-21)

**Result: PyBullet 3/3, Isaac 0/3.** The Shadow Hand E3M5 right from dex-urdf (`robots/hands/shadow_hand`,
Apache-2.0, pinned f5e7132f) is the third hand on the shared lab bench (`hand_bench`). It runs as `asset_shadow_bench`
on fixture `shadow_bench` through the lab articulation interface. Its grasp cycle passed on PyBullet in every run. On
Isaac the same grasp closed without lifting the block in every run. Implemented, experimental; no physical
qualification.

## The port

`shadow_bench.py` (on `hand_bench`) and `scripts/provision_hand_bench.py shadow`:

- **Source kept:** the forearm, the two wrist joints and the 22 finger and thumb joints, with their limits, inertias
  and primitive and mesh collisions. The URDF drives J1 and J2 of each finger independently. The real hand, and the
  lab's native MuJoCo Shadow, couple them through one J0 tendon; the bench grasp commands them separately.
- **Dropped:** the source's own `world` link and its fixed `world_joint` (a quarter turn about z). The bench post
  carries the forearm instead. `hand_bench` refuses a source world joint that is not fixed or a world link with
  geometry or inertia.
- **Mount:** rpy (π/2, 0, π/2) hangs the hand palm down with the fingers along world +x and the thumb toward +y.
- **Servos:** the lab rule (kp 40 × effort, kd 8 × √effort, at most 0.35 rad/s).
  - Fingers keep the source 2 N·m; the thumb joints keep their own limits (THJ1 1 N·m).
  - The wrist carries the palm at 10 N·m, the source WRJ2 limit.
  - The flexion joints are grip channels (FF/MF/RF/LF J3–J1, THJ4–THJ1).
- **PyBullet drive keys:**
  - `pybullet_solver_iterations: 400`. At the default 50, the light chain (a 120 g distal on a 17 g middle link)
    could not hold its pose: the 2 N·m motors delivered about 0.02 N·m and J1/J2 sagged 0.6–0.9 rad under gravity.
    200 iterations held every joint within 0.006 rad. A 480 Hz step instead still sagged 0.44 rad and was removed.
  - `pybullet_explicit_massless_frames: true`. Without it, Bullet gives the empty `ee_link` and `imu` frames 1 kg each.

## The fixture and the grasp

- **Fixture:** `shadow_bench.world` holds a loose 30 mm, 100 g cube on a 12 × 12 mm post at (0.361, 0.02). The block
  top sits 40 mm under the palm at the lowest lift.
- **Grasp (`GRASP_STAGES`, `GRASP_SECONDS` 6 s and 4 s):** inverse kinematics on the PyBullet model places the pads.
  - The first and middle fingertip pads go 16 mm apart on the +x face, the thumb tip pad on the -x face.
  - Every target stays at least 0.1 rad inside the joint limits; a pad loaded at a soft stop pushes the joint past
    the 0.01 rad articulation bound.
  - Every digit first takes a pre-shape 10 mm outside the faces, then all squeeze together to 1 mm inside.
  - The release is the default: every grasp joint to Home at once.
  - The ring and little fingers and the wrist stay at Home.
- **Block placement:** the world places the block 1 mm toward the fingers from the designed contacts. Offline,
  placements up to 2 mm toward the fingers passed and 2 mm toward the thumb failed.

## Lab round (`run_round.sh`)

The round built the packages, provisioned the hand and ran the tests (444 passed, 45 skipped). A spawn probe followed,
then three cycles per backend through the unchanged December 17 `hand_cycle.py`, judged by simulator truth.

| Run | Rise | Hold tilt (limit 0.15) | Slip | Shift while closing | Release motion (limit 5 mm) | Result |
|---|---|---|---|---|---|---|
| pybullet-1 | 50.0 mm | 0.061 rad | 0 | 1.7 mm | 3.9 mm | pass |
| pybullet-2 | 49.9 mm | 0.049 rad | 0 | 1.5 mm | 3.8 mm | pass |
| pybullet-3 | 50.0 mm | 0.059 rad | 0 | 1.7 mm | 4.1 mm | pass |
| isaac-1 | 0 | 0.000 rad | 0 | 0.4 mm | 0 | fail: lift |
| isaac-2 | 0 | 0.000 rad | 0 | 0.5 mm | 0.1 mm | fail: lift |
| isaac-3 | 0 | 0.000 rad | 0 | 0.4 mm | 0 | fail: lift |

On Isaac the hand closed, lifted 50 mm and lowered again with no fault, and the block never left its post. The
PyBullet release margin is about 1 mm.

`results/spawn-pybullet.json`: over the first 20 s after launch, with no command, the block stays on its post and no
joint moves more than 0.01 rad.

## Superseded lab attempts (kept)

- **`results/superseded-lift0-spawn/`:** the first cycle found the block already on the floor (0.306, 0.017), lying
  on its side. THJ4 had crossed its bound before any command.
- **`results/superseded-home-spawn/`:** I took the thumb's Home pose for the cause and spawned the bench at Home
  (lift raised). Two cycles failed the same way. A spawn probe (`spawn-pybullet.json` there) shows every finger
  flexing about 0.3 rad within 0.2 s and the block thrown off by 0.23 s.
- **Cause:** `pybullet_explicit_massless_frames` gave the bench's empty root `world` link 1e-6 kg. Its rule keeps an
  empty floating root dynamic, and the spawner loads robots with a free base, so the whole welded hand fell freely
  as soon as physics started. The offline harness loaded the hand with a fixed base and never saw it.
- **Fix:** `urdf_inertia.bullet_frame_inertials` now leaves an empty root named `world` as it is; Bullet already loads
  such a root static. The Allegro and LEAP benches never used that key, and the mobile robots that use it have
  floating roots, so neither is affected. The Home spawn was reverted.

## Isaac findings (not fixed)

**Resolved later the same day** ([armature round](../r58-shadow-isaac-hold-2026-12-21/README.md)): the sag was PhysX
not converging on the light finger chain, fixed by a declared joint armature (the Menagerie Shadow's 0.0002 kg m²),
and Isaac takes its own grasp with the thumb tip flexed to 0.05: Isaac 3/3. The findings below are kept as measured.

`results/traces/`: joints and block truth every 0.2 s through the close and lift, with the bench grasp.

- **Servo sag on Isaac.** Before any command, J2 of each finger sits 0.27–0.29 rad flexed and THJ4 0.25 rad;
  PyBullet holds 0.000–0.002. At the end of the pre-shape, J2 is still 0.09 rad past its target. The finger links'
  gravity load is about 0.05 N·m against 2 N·m servos, so this is not plain gravity.
  - The LEAP on Isaac tracks its grasp within 0.06 rad.
  - Raising the Isaac finger stiffness 10 times (`isaac_position_gain_scale`, as on the TIAGo wrist) halved the sag
    (J2 0.10–0.16 rad at Home) and brought the closed angles close to PyBullet's. It did not lift the block, so it
    was reverted (`isaac-gain10.json`).
- **The thumb does not load the block on Isaac.**
  - On PyBullet the thumb tip joint THJ1 is pushed from -0.161 to -0.218 rad by the contact.
  - On Isaac THJ1 stays at -0.161, while the fingers still push the block 2 mm toward the thumb.
  - The thumb is at the edge of its reach in this design: THJ4 and THJ1 sit on their 0.1 rad margins, and the thumb
    pad ended 5 mm from its target in the inverse kinematics.
- **Isaac candidates** (`results/candidates/`, through the December 20 `cycle_candidate.py`): 13 grasps, none passed.
  - Seven at the lab gains, with deeper squeezes (3, 5 mm, thumb 4 mm) and J1 flexed 0.2–0.4 rad more: the block
    never rose.
  - Six with the 10× Isaac gains and the thumb driven 6–15 mm deeper. At 6 mm the block still did not rise. From
    8 mm the thumb reached it, but the grip was unbalanced: 8 and 10 mm knocked the block off its post, 10 mm with a
    3 mm finger squeeze and 15 mm lifted it 30 mm but turned it 1.9–2.4 rad.
- **Remaining:** an Isaac grasp needs its own design in the lab on Isaac (`shadow_bench.grasp_stages`, as the LEAP and
  Allegro have). Likely changes: the block nearer the thumb, or a thumb pose that meets the face squarely.

## Offline design (`design/`)

`design.py` copies the LEAP harness with the spawner's damping cap, the solver iterations and the massless frames.
`ik.py`, `tripod.py` and `tripod2.py` place the pads. Each search's script and results are kept.

| Search | What changed | Cycles run | Passed |
|---|---|---|---|
| s1 | thumb opposition, then three fingers fold; placements and sizes | 48 | 0 (39 bound faults) |
| s2 | inverse-kinematics tripods, targets for a shrunk block | 24 | 0 (all rejected or faulted at limits) |
| s3, s4 | the same at 240 and 480 Hz | 72 | 0 |
| s5 | targets 0.1 rad inside the limits, fingers first | 21 of 108 | 0 |
| s5b | s5 with 400 solver iterations | 21 of 108 | 0 (pinches of 20–55 N, the block squirts out) |
| s6 | 1–3 mm squeeze, 50/100 g, positions, release orders | 204 of 216 | 3 (all 50 g, one placement) |
| s7 | beyond the s6 passes | 20 of 144 | 7 |
| s8 | robustness of the s7 100 g pass: ±2 mm, friction 0.8 | 36 | 12 |
| s9 | a real tripod (the middle finger missed the block before, see below) | 64 | 0 (fingers first push the block off) |
| s10 | pre-shape, then all squeeze together | 32 of 40 | 2 |
| s11 | robustness of the s10 passes: ±2 mm, a 20 mm post | 36 | 9 |

- Searches s1–s5 ran before the solver fix, with sagging fingers, so their results do not show what the hand can do.
- Through s8, `tripod.py` fixed the middle fingertip at y = 0.011 whatever the block's position. With the block at
  y = 0.04 it missed, so those passes were two-point pinches. `tripod2.py` places both fingertips relative to the
  block.
- s11 chose the 1 mm squeeze on the 12 mm post: placements of 0 to +2 mm in x passed 5 of 6, and -2 mm failed all
  three. The 20 mm post moved the released block 5–9 mm.
- Friction 0.8 failed every s10 design; the world declares 1.0.

## Host note

From 01:33 to 01:35 my offline PyBullet probes (stab.py ×5, trace4.py ×3, single core) ran without the physics lock
while Codex's PyBullet run was active (launch pid 4165285, `mobile_fetch_lab_f100_walled`, started 01:32:57). Every
later probe, search, build and lab run took the lock (`design/quiet-host-breach.txt`).

## Files

- `run_round.sh`, `run_case.sh`, `run_spawn_probe.sh`, `spawn_probe.py`: the round.
- `run_candidate.sh`, `run_isaac_candidates.sh`, `run_close_trace.sh`, `run_reprovision.sh` and `isaac_design/`: the
  Isaac work.
- `results/round-worktree.diff`: the worktree at the round, with Codex's uncommitted changes, gated off by their keys.
- `runtime-sha256.txt`: the installed files and the provisioned description `472677b7…`.
- The queue scripts in `design/` name the session scratch directory they ran from.
