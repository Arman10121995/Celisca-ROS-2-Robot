# R5.8 Shadow Hand on Isaac: joint armature and an Isaac grasp (2026-12-21)

**Result: Isaac 3/3, PyBullet 3/3.** The [morning round](../r58-shadow-urdf-2026-12-21/README.md) left the bench Shadow
Hand (`asset_shadow_bench`) at Isaac 0/3: its finger servos sagged and the thumb never loaded the block. Both had one
cause each, found and fixed here:

- **The sag was PhysX, not the grasp.** The light finger chain needs rotor inertia. The Isaac articulation now takes a
  declared joint armature (`isaac_joint_armature`). The Shadow declares the MuJoCo Menagerie Shadow Hand's own
  0.0002 kg m² on every hand joint, and every watched joint then holds Home within 0.014 rad (0.253 before).
- **The thumb tip did not reach the block on Isaac.** With the servos holding, the bench grasp still lifted nothing.
  Isaac has its own declared grasp: the same stages, with the thumb tip (THJ1) flexed to 0.05 in the squeeze
  (`shadow_bench.grasp_stages('isaac')`). PyBullet keeps the bench grasp.

Implemented, experimental; no physical qualification. The provisioned identity is now `91cafc51` (was `472677b7`):
the contract carries the armature.

## The Home offset (`hold_probe.py`)

`hold_probe.py` imports the bench URDF as the lab runtime does (December 20 self-contact probe), authors the contract's
drives and holds Home in the air, at the lab's 60 Hz, with no world. Each variant removes one candidate cause
(`queue1.sh`, `queue2.sh`; `results/*.json`).

| Variant | FFJ2 | THJ4 | WRJ1 | What it shows |
|---|---|---|---|---|
| base (as the lab) | 0.253 | 0.215 | 0.029 | the lab offset reproduced in the air; no contacts |
| self-collision off | 0.253 | 0.215 | 0.029 | identical |
| self-collision on | 0.253 | 0.215 | 0.029 | identical; neighbouring links touch at zero force |
| gravity off | 0.000 | 0.000 | 0.000 | gravity is the only load |
| solver 64/16 (was 32/1) | 0.145 | 0.111 | 0.016 | halved: the drive does not converge |
| armature 0.001 kg m² | 0.000 | 0.003 | 0.005 | held |
| armature 0.0005 | 0.000 | 0.005 | 0.007 | held |
| **armature 0.0002 (Menagerie)** | **0.000** | **0.011** | **0.010** | held; the ten watched joints within 0.014 rad |

- **The drives were configured as declared.** The live PhysX values are stiffness 80, damping 11.3, maximum effort
  2 N m on the fingers (400, 25.3 and 10 on the wrist), at 32 position and 1 velocity solver iterations.
- **They did not deliver it.** At 0.253 rad from its target FFJ2's drive gave 0.044 N m, just its gravity load: an
  effective stiffness of 0.17 N m/rad against 80. The joints that failed drive a light link carrying a heavy one
  (the 17 g middle link under the 120 g distal). dex-urdf's URDF notes that it raised the distal mass tenfold "to fix
  the position drive issue in PhysX".
- **Source of the value.** The MuJoCo Menagerie Shadow Hand (`shadow_hand/right_hand.xml`, class `right_hand`)
  declares `armature="0.0002"` on every joint. The bench adds it on Isaac only (`shadow_bench.ISAAC_ARMATURE`).
  PyBullet passes with its 400 solver iterations and keeps the source joints.
- The base run's live-value section failed on one getter (`get_max_joint_velocities`). `base-view` repeats it with
  each value read separately, at the same result (`progress.txt` notes the change).

## Lab round with the armature (`run_round.sh`)

The round built `robot_lab_utils` and `robot_lab_isaac`, provisioned the hand and ran the tests (105 passed). Then three
cycles per backend ran with the unchanged bench grasp, through the December 17 `hand_cycle.py`.

| Run | Rise | Hold tilt | Release motion | Closing shift | Result |
|---|---|---|---|---|---|
| isaac-1..3 | 0 | 0.000 rad | 1.3 mm | 1.4-1.5 mm | fail: lift |
| pybullet-1 | 50.0 mm | 0.055 rad | 3.5 mm | 1.8 mm | pass |
| pybullet-2 | 50.2 mm | 0.073 rad | 4.0 mm | 1.8 mm | pass |
| pybullet-3 | 50.1 mm | 0.063 rad | 3.8 mm | 1.6 mm | pass |

On Isaac the closed joints now match their targets within 0.002 rad (before: J2 still 0.09 rad past it after the
pre-shape). The block still did not rise: the thumb tip stayed at its commanded -0.161 rad with nothing pushing it.

## The Isaac grasp (`grasp_probe.py`, `grasp_variants.py`)

`grasp_probe.py` runs a grasp on Isaac without ROS: the same import, drives and armature, the hand links' declared
friction 1 (min combine), the `shadow_bench` post and loose block, and the lab lift feedforward. Targets ramp at each
joint's 0.35 rad/s, as the ROS-side servo does. Each candidate starts from Home with the block reset. It reports the
block pose after every stage and every contact with the block.

- **Screen `thumb1`** (`results/screens/thumb1.json`, 25 candidates): the bench grasp reproduces the lab. The thumb tip
  touches the block at 0.02 N, the first finger pushes it at 1.6 N, and it never rises. The squeeze stage was then
  varied with THJ5, THJ4 and THJ2 pushed 0.05 rad past the bench margins and THJ1 at -0.161, 0 and 0.2.
  - Flexing THJ1 alone, with the other thumb joints at the bench values, lifted the block 49 mm. At THJ1 0 the thumb
    pushed with 3.6 N and the hold tilt was 0.044 rad; at 0.2 it pushed with 7.3 N at 0.045 rad.
  - Four other combinations knocked the block off its post (THJ2 at -0.648 with THJ1 0 among them), so the thumb
    swing and rotation stay at the bench values.
- **Screen `thumb2`** (`results/screens/thumb2.json`): THJ1 at 0, 0.05, 0.1, 0.15 and 0.2, the block at the world pose
  and 1 mm off in +x, -x, +y and -y, through set-down, the default release and the raise.
  - Every one of the 25 lifted 48.9-49.5 mm.
  - THJ1 0 and 0.05 released 5/5 within 3.1 mm (tilt 0.037-0.062 rad).
  - At 0.1 the release moved the block 3.0-4.2 mm, at 0.15 4.5-5.1 mm, and at 0.2 5.5-6.3 mm (over the 5 mm limit).
  - The declared grasp takes THJ1 0.05, the middle of the passing range.

## Lab cycles with the declared Isaac grasp (`run_declared.sh`)

The rebuild passed (4 Shadow tests). Then three Isaac cycles ran through the December 20 `cycle_candidate.py
--module shadow_bench --simulator isaac`, which runs the unchanged `hand_cycle.py` with `grasp_stages('isaac')`. The
contract did not change, so the identity stayed `91cafc51`.

| Run | Rise | Hold tilt (limit 0.15) | Slip | Closing shift | Release motion (limit 5 mm) | Result |
|---|---|---|---|---|---|---|
| declared-isaac-1 | 49.2 mm | 0.042 rad | 0 | 0.8 mm | 3.0 mm | pass |
| declared-isaac-2 | 49.1 mm | 0.039 rad | 0 | 0.8 mm | 3.0 mm | pass |
| declared-isaac-3 | 49.2 mm | 0.042 rad | 0 | 0.8 mm | 2.8 mm | pass |

The lab closed THJ1 to 0.047 for the 0.05 target, and no articulation fault was raised. The block ended 2.2-2.5 mm
from where it started.

## What changed

- `isaac_spawner._isaac_joint_armature` validates `isaac_joint_armature`: configured joints only, finite,
  0 to 0.01 kg m². The spawner passes it to the runtime as `articulation_armature`.
- `isaac_runtime._author_articulation_drives` authors PhysX joint armature with the drives. No other robot declares
  the key, so they are unchanged.
- `shadow_bench`: `ISAAC_ARMATURE`, and `articulation()` declares it on all 24 hand joints (not the lift).
  `BACKEND_GRASP_STAGES` and `grasp_stages()` give Isaac its grasp, as `leap_bench` does.
- `provision_hand_bench.py shadow` lists the armature among the lab changes.
- Tests: `test_isaac_joint_armature.py` (new), `test_shadow_bench.py` (armature, both backends' targets within the
  0.1 rad margins, the Isaac grasp).

## Host note

Every probe, build, test and lab cycle in this folder took the physics lock. Codex's MuJoCo F100 runs held it before
and between them.

## Files

- `hold_probe.py`, `run_probe.sh`, `queue1.sh`, `queue2.sh`: the Home-hold screen.
- `run_round.sh`, `run_case.sh`: the armature round. `results/round-worktree.diff` is the worktree at the round;
  `results/round-installed.sha256` lists the installed files (that `shadow_bench.py` predates the Isaac grasp).
- `grasp_probe.py`, `grasp_variants.py`, `run_grasp_probe.sh`: the Isaac grasp screens.
- `run_declared.sh`: the declared-grasp cycles; `results/declared-shadow-bench.sha256` shows the installed module
  matching the source.
- The run logs are in `/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221/`.
