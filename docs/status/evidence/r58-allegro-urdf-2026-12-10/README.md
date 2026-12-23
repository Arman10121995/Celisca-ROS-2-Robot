# R5.8 / I8: the Allegro hand on PyBullet and Isaac (December 10, 2026)

**Status: implemented, experimental.** The Wonik Allegro right hand now runs
on two more backends: **PyBullet 3/3 and Isaac 3/3**. On each it:

1. grasps a box from a post;
2. lifts it 5 cm and holds it 3 s;
3. sets it back down and releases it.

Until now every lab hand ran on MuJoCo only. The Menagerie hands are MJCF
models and use MuJoCo-only actuation.

**Correction (2026-12-23).** PyBullet gave this robot 2 kg too much: Bullet assigns 1 kg to every link without an
`<inertial>`, and two bench links have none. The numbers below stand as measured on that heavier robot. At the source
mass PyBullet still passes 3/3, with the grasp declared since December 20 ([source-mass round](../r58-hand-source-mass-2026-12-23/README.md)). Isaac is not
affected.

## Source and licence

| Part | Source | Licence |
|---|---|---|
| Allegro right hand URDF, meshes | `dexsuite/dex-urdf` at `f5e7132f`, `robots/hands/allegro_hand/allegro_hand_right.urdf` | repository MIT; the hand directory's own LICENSE is BSD-3-Clause (Copyright (c) 2016, SimLab) |

**Install.** `scripts/provision_allegro_bench.py` installs it as
`asset_allegro_bench`. It refuses to install unless:

- the checkout is at the pinned revision;
- both licence texts are present;
- no mesh path escapes the hand directory.

**Records.**

- **Source catalogue.** `dex_urdf_vendor` in
  `docs/status/asset-sources-2026-10-05.yaml`.
- **Receipt.** `integration.json`, beside the installed model, records the
  licence hashes, the source hash and the mesh hashes.

**The Stretch.** `hello-robot/stretch_urdf` is under the Clear BSD licence
(Hello Robot Inc.), so it can be used. Its port to other backends was not
done in this round.

## The bench (`robot_lab_utils/allegro_bench.py`)

**The hand is the source.** Its sixteen revolute joints, limits, inertias,
box collisions and fingertip meshes are unchanged. The only change is to
names: dotted link and joint names (`joint_0.0`) become `joint_0_0`, because
Isaac's URDF importer renames them and USD paths refuse dots.

**What the lab adds:**

- **A mount.** A fixed post anchored to `world`, so every bridge welds it,
  and one prismatic lift, `hand_lift`: 0–0.10 m, 100 N, 0.1 m/s.
- **Orientation.** The hand hangs palm down with its fingers along +x.
- **Finger servos.** The finger servos declare **0.7 N·m**, the Allegro V4's
  maximum joint torque as vendor listings publish it. That is inside the
  URDF's 10 N·m. The lab servo rule then gives kp 28 N·m/rad, kd 6.7 and
  0.35 rad/s. PyBullet drives a position joint at its full declared effort,
  so the URDF value would crush or shove a 100 g box.
- **Grip channels.** The flexion joints are grip channels: they keep a
  bounded squeeze across Stop.
- **Friction.** The hand's links declare friction 1.0 as Gazebo `<mu1>`
  blocks, which PyBullet and Isaac read. The source declares none, and
  Bullet's default 0.5 let the grip slip (the fingertips are rubber on the
  real hand).
- **Interface.** The hand is driven through the lab's shared URDF
  articulation interface (`/molar/articulation/*`): heartbeat, Stop,
  source-bounded targets and measured holds. TIAGo uses the same interface.

**The fixture (`allegro_bench`).**

- **Contents.** A loose 50 mm, 100 g box on a 30 mm post at (0.075, 0). The
  box top sits 2 mm under the palm at the lowest lift.
- **Why the post is narrow.** It is narrower than the box, so the fingers
  can fold below the box's edges.
- **Registration.** `sim_maps.yaml` and the registry list it for PyBullet and
  Isaac.

## The grasp (`allegro_bench.GRASP`)

**Design method.** The grasp was designed offline in PyBullet with the same
articulation contract and the spawner's motor rule. A candidate counted only
if it passed the whole cycle with the box placed 3 mm off-centre either way
**and** with the hand friction halved.

**Design path.**

1. **First pose: a pinch.** The thumb tip pressed against the side of the
   middle finger's proximal link. It held offline only within ±1.5 mm of
   placement and failed in the lab bridge: the box slid while closing, and
   the fingers reached their targets without touching it.
2. **Final pose: a fold-over grasp, closed in two stages**
   (`GRASP_STAGES`).
   - **Fingers first.** Index, middle and ring fold down past the box's far
     face: proximal joint 1.57 rad, middle and distal joints 0.6 rad.
   - **Then the thumb.** It closes under the palm on the near face:
     rotation 0.8, flexion 1.5.
   - **Why stages.** Closed all at once, it passed PyBullet 3/3 but Isaac
     only 1/3. The thumb swings in from +y, and in two Isaac runs it shoved
     the box 28 mm sideways before the fingers held it; the box then fell on
     the lift.
   - **Offline robustness.** Across ±6 mm of placement and hand friction 0.5
     and 1.0, the staged close held in about 7 of 10 variants. It tolerates
     only a few millimetres of error.

## Cycle (`allegro_cycle.py`, `run_case.sh`)

**The cycle.**

1. lower the lift to the grasp height;
2. close to `GRASP`;
3. lift 5 cm and hold 3 s;
4. lower;
5. open to Home and raise.

Phases wait for simulated time. The box is judged by simulator truth
(`/simulation/free_bodies`); there are no contact sensors.

| Check | Pass |
|---|---|
| grasp | the box moves less than 10 mm while the hand closes |
| lift | the box rises 50 ± 10 mm, off its post |
| hold | over 3 s it slips less than 10 mm against the hand and tilts less than 0.15 rad |
| return | lowered, it is back on its post within 5 mm of its start height |
| release | opening and raising the hand moves it less than 5 mm and leaves it upright |

These are the MuJoCo hand receipts' limits, judged by truth instead of
contact forces.

**Release criterion corrected.** The release check first compared the final
pose with the box's start. In the first passing PyBullet run that failed
only because the grasp had already moved the box 7 mm, which the grasp check
allows. Release is now judged against the pose where the box was set down.

| Run | Rise | Hold slip | Hold tilt | Shift while closing | Release motion | Result |
|---|---|---|---|---|---|---|
| PyBullet 1 | 48.3 mm | 0.3 mm | 0.125 rad | 3.5 mm | 0.5 mm | **passed** |
| PyBullet 2 | 48.3 mm | 0.0 mm | 0.121 rad | 4.7 mm | 0.7 mm | **passed** |
| PyBullet 3 | 48.4 mm | 0.2 mm | 0.144 rad | 4.0 mm | 1.3 mm | **passed** |
| Isaac 1 | 50.0 mm | 0.0 mm | 0.069 rad | 5.6 mm | 1.3 mm | **passed** |
| Isaac 2 | 49.9 mm | 0.0 mm | 0.052 rad | 5.7 mm | 1.9 mm | **passed** |
| Isaac 3 | 49.9 mm | 0.0 mm | 0.052 rad | 5.7 mm | 1.8 mm | **passed** |

**Reading.**

- **No faults.** No articulation fault occurred in any run.
- **PyBullet holds tilted.** It holds the box pitched 0.12–0.14 rad, close
  to the 0.15 limit.
- **Isaac holds it flatter** (0.05–0.07 rad) and lifts the full 50 mm.
- **Repeatable.** Both backends repeat within a few millimetres.

## Fixes on the way (`progress.txt`)

1. **The box was not loose.** The world declared it without
   `<static>false</static>`, so the bridges built it static.
2. **Default friction.** Bullet's default hand friction (0.5) let the box
   slip. The hand now declares 1.0.
3. **Wall-clock phases.** The cycle timed its phases by the wall clock. It
   now waits for simulated time.
4. **The pinch never loaded.** It was redesigned as the fold-over grasp.
5. **Dotted names.** Isaac refused them as USD names. Its importer also
   renames them, so the joint contract would have missed. The bench renames
   them, and PyBullet was re-run on the renamed model.
6. **Isaac spawn positions.** Isaac started every joint at 0. The thumb
   rotation's range starts at 0.263 rad, so the measured value faulted the
   articulation at once. PyBullet already places joints whose range excludes
   zero at their contract home. The Isaac runtime now does the same, at
   start and on reset (`_place_articulation_spawn`). The only other
   installed Isaac robot with such joints is the Kinova arm (joints 2, 3
   and 5 at 3.14 rad). On Isaac it now starts initialized with no fault
   (`kinova-isaac.json`, `articulation_state_probe.py`). Before the change
   it would have faulted on its first sample.
7. **Thumb shove.** Closing every joint at once let the thumb shove the box
   on Isaac (1/3). The close is now staged.

**Superseded results** are kept on the SSD:

- `superseded-dotted-names/`: PyBullet 3/3 on the dotted model, and Isaac
  refusing its friction;
- `superseded-isaac-spawn/`: Isaac faulting at start;
- `superseded-simultaneous-close/`: PyBullet 3/3 and Isaac 1/3 with the
  one-stage close.

## Limits

- **Few runs.** Three runs per backend; one box, one pose, one fixture.
- **Close to the tilt limit.** PyBullet holds the box tilted 0.12–0.14 rad
  (limit 0.15).
- **No contact forces.** The pass is by truth; this fixture records no
  contact forces.
- **Narrow tolerance.** The grasp is designed, not planned, and it tolerates
  only a few millimetres of placement error.
- **No sensors on the hand.** The hand has no tactile or joint-torque
  sensing.
- **No MuJoCo bench.** The MuJoCo Allegro remains the separate native
  Menagerie hand.
- **Other hands.** Shadow Hand, DEX-EE, Robotiq and UMI were not ported.
- **Stretch.** Not ported.

## Files

- **Scripts.** `allegro_cycle.py`, `run_case.sh`, `run_round.sh` (the final
  round, three runs per backend), `run_isaac.sh` (the superseded Isaac
  re-run), `articulation_state_probe.py`.
- **Design.** `design/`: the offline harness and the search results.
- **Results.** `results/`, the run reports.
- **Runtime.** Logs are on the SSD under
  `robot_lab_runtime/r58-allegro-urdf-20261210`. Their hashes are in
  `runtime-sha256.txt`.
