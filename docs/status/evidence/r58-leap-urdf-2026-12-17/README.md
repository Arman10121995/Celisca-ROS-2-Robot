# R5.8 / I8: the LEAP hand on PyBullet and Isaac (December 17, 2026)

**Status: implemented, experimental. PyBullet 3/3, Isaac 2/3.** The LEAP right hand is the second URDF hand on
the lab bench. It uses the Allegro's bench, lift, articulation interface and truth-judged cycle. It is a new lab
hand: the lab had no LEAP hand on any backend before.

**The Isaac failure.** One Isaac run was stopped by the articulation safety fault: the fingers forced the thumb
roll past its source bound. **On Isaac, folding the fingers presses on the thumb in every run**, including in the
air. PyBullet, where the grasp was designed, does not reproduce that contact. See [Isaac](#isaac-the-fingers-press-on-the-thumb).

**Correction (2026-12-20).** The thumb probe below did not run "in the air". The lab spawns the hand at lift 0.0,
the grasp height, and holds it there until a lift command; `thumb_probe.py` sent none, so it closed on the block.
Isaac also imports this hand without self-collision. The Isaac thumb push is therefore the grasp itself: the
fingers drive the block into the thumb. It is not finger-thumb contact. Isaac now has its own grasp, 3/3
([receipt](../r58-isaac-self-collision-2026-12-20/README.md)). The measurements below stand; their explanation does
not.

**Correction (2026-12-23).** PyBullet gave this robot 5 kg too much (Bullet assigns 1 kg to every link without an
`<inertial>`). The PyBullet numbers below stand as measured on that heavier robot. At the source mass PyBullet passes
3/3 with a new grasp common to both backends ([source-mass round](../r58-hand-source-mass-2026-12-23/README.md)).

## Source and licence

| Part | Source | Licence |
|---|---|---|
| LEAP right hand URDF, meshes | `dexsuite/dex-urdf` at `f5e7132f`, `robots/hands/leap_hand/leap_hand_right.urdf` | repository MIT; the hand directory's own `LICENSE.txt` is MIT (Copyright 2023 Ananye Agarwal) |

**Not chosen: the Shadow Hand.** The dex-urdf Shadow Hand is GPL-3.0.

**Install.** Run `scripts/provision_hand_bench.py leap --download`. It installs `asset_leap_bench`, identity
`1b677a8e`, with the same checks as the Allegro:

- the checkout is at the pinned revision;
- both licence texts are present;
- no mesh path escapes the hand directory.

**Records.** The source catalogue entry `dex_urdf_vendor` now also lists `robots/hands/leap_hand`.

## Shared bench (`robot_lab_utils/hand_bench.py`)

**What changed.**

- **`hand_bench.py`.** The Allegro bench was generalised: a `Hand` record per hand, plus the shared bench,
  lift and lab servo rule.
- **`allegro_bench.py` and `leap_bench.py`.** Each is now a hand record over it.
- **`scripts/provision_hand_bench.py`.** It replaces the Allegro provisioner. `provision_allegro_bench.py` stays
  as a wrapper, for the documented command.

**The Allegro is unchanged.** The refactor reproduces the December 10 Allegro install byte for byte:

- the description and the contract;
- identity `72c760ce`;
- the receipt;
- the installed `robots.yaml`, `registry_robots.yaml` and `integration-report.json`.

## The LEAP bench (`robot_lab_utils/leap_bench.py`)

**The hand is the source.** Its sixteen revolute joints, limits, inertias, box collisions and tip meshes are
unchanged.

- **Names.** The source names its joints `0`…`15`, and USD prim names cannot start with a digit. The bench calls
  them `joint_0`…`joint_15`.
- **Joint layout.** Per finger, the first joint is abduction and the second the MCP flexion. Thumb: 12 swing,
  13 roll, 14 and 15 flexions.

**What the lab adds.**

- **Mount.** The same post and 0–0.10 m lift as the Allegro bench. The hand hangs palm down, fingers along +x
  (LEAP's frame matches the Allegro's).
- **Servos.** They declare the source limit, 0.95 N·m. The lab rule gives kp 38, kd 7.8 and 0.35 rad/s.
- **Grip channels.** The flexions 1–3, 5–7, 9–11, 14 and 15.
- **Friction.** The declared hand friction is 1.0, as on the Allegro bench. The grasp was designed to hold at 0.5
  too.

**The fixture (`leap_bench`).**

- **Contents.** A loose 40 mm, 100 g cube on a 12 mm post at (0.063, 0.02). Its top sits 5.2 mm under the palm at
  the lowest lift.
- **Why 40 mm.** With the fingers and the thumb hanging straight down, about 48 mm separate them.
- **Why the post is narrow.** Over wider posts the thumb or fingers land on it when the block is set down.
- **Registration.** `sim_maps.yaml` and the registry list it for PyBullet and Isaac.

## The grasp (`leap_bench.GRASP_STAGES`)

**Design method.** Designed offline in PyBullet (`design/`) with the lab contract and the spawner's motor rule. Each
candidate was scored over block placement ±3 mm in x and y and hand friction 0.5 and 1.0.

**Close.**

1. **Thumb (6 s).** It swings down beside the block's near face (joint 12 at 1.57) and flexes once (joint 14 at
   0.25).
2. **Fingers (7 s).** The three fingers fold down past the far face (MCP 1.85, distal joints straight) and squeeze
   the block against the thumb.

**Release (`RELEASE_STAGES`, `RELEASE_HOLD`).**

1. The fingers open while the thumb flexion is held at its measured angle.
2. Then the thumb flexion opens.
3. Then the thumb swings out.

**Offline.** The grasp held 18 of 18 variants, and 23 of 24 with the block also 6 mm off in −y.

**What the design ruled out** (details in `design/README.md`):

| Tried | Result |
|---|---|
| The Allegro's 5 s and 4 s stages | The fingers never squeezed: at 0.35 rad/s the MCP joints need about 5 s just to reach the block |
| Curled thumb tip (joint 15) | It sat under the block and jammed the set-down |
| Wider posts | They jam the set-down (16 mm 15/24, 20 mm 7/24, 24 mm 1/24) |
| Opening every joint at once | 13/18: it knocked a block sitting 3 mm toward the fingers off its post |
| Opening the thumb first | 3/18 |
| Releasing the thumb flexion with the fingers | 15/18 |
| Lower index targets or no index | They lose the hold (at most 9/24) |

## Cycle (`hand_cycle.py`, `run_case.sh`, `run_round.sh`)

**What it is.** `allegro_cycle.py` made generic: the stages, their durations and the release groups come from the
bench module.

**Checks.** The same as the Allegro's, by simulator truth:

| Check | Pass |
|---|---|
| grasp | the block moves less than 10 mm while the hand closes |
| lift | it rises 50 ± 10 mm off its post |
| hold | over 3 s it slips less than 10 mm against the hand and tilts less than 0.15 rad |
| return | lowered, it is back within 5 mm of its start height |
| release | opening and raising moves it less than 5 mm from where it was set down and leaves it upright |

**One stricter check.** The release must also hold 3 s after the raise (`settled`).

**Per-stage samples.** The cycle records the block after each close and open stage.

## Results

**Final round** (`results/`):

| Run | Rise | Hold slip | Hold tilt | Shift while closing | Release motion | Result |
|---|---|---|---|---|---|---|
| PyBullet 1 | 50.0 mm | 0.1 mm | 0.047 rad | 2.5 mm | 1.5 mm | **passed** |
| PyBullet 2 | 50.0 mm | 0.1 mm | 0.047 rad | 2.5 mm | 1.6 mm | **passed** |
| PyBullet 3 | 50.0 mm | 0.1 mm | 0.047 rad | 2.5 mm | 1.5 mm | **passed** |
| Isaac 1 | 51.1 mm | 0.3 mm | 0.034 rad | 6.4 mm | 3.7 mm | **passed** |
| Isaac 2 | 51.2 mm | 0.3 mm | 0.034 rad | 6.1 mm | 4.4 mm | **passed** |
| Isaac 3 | 11.4 mm | — | — | 6.8 mm | — | **failed**: articulation fault, `joint_13` outside source bounds, at the lift |

**The Isaac 3 failure.** The fault latched the articulation: the lift stopped after 11 mm and every later command
was refused. That is the safety gate doing its job.

**Superseded rounds** (in `results/superseded-*/`):

| Round | Release | PyBullet | Isaac | Why it fell short on Isaac |
|---|---|---|---|---|
| Two-stage probe | fingers, then thumb | — | 0/1 | release 5.1 mm |
| Three-stage probe | fingers, thumb flexion, thumb swing | — | 0/1 | release 5.7 mm |
| Round 1 | three-stage, thumb still squeezing | 3/3 | 1/3 | release 4.9, 5.4, 5.3 mm |

**What round 1 showed.** The per-stage samples gave all three Isaac runs the same rest pose after the fingers
opened. The still-squeezing thumb flexion pushed the released block about 5 mm. Holding the thumb flexion at its
measured angle fixed that: Isaac release 3.7 and 4.4 mm.

**Probes** (`results/probes/`):

- `probe-pybullet` passed.
- `stages-isaac` passed with the three-stage release, before the settled check existed. Its block ended tilted
  0.098 rad.

## Isaac: the fingers press on the thumb

**What happens.** In every Isaac run, closing the fingers forced the thumb:

- **Thumb swing (joint 12):** 1.89–1.90 rad against its 1.57 target.
- **Thumb roll (joint 13):** −0.474 to −0.477, against its −0.47 source limit. The fault threshold is 0.01 past
  the limit, so this is within about 6 mrad of tripping.

On PyBullet the thumb stayed at 1.566 and 0.

**Diagnosis, in the air** (`thumb_probe.py`, hand raised clear of the block, `results/probes/thumb-*.json`):

| Isaac variant | Thumb after its own stage (12 / 13) | After the finger stage (12 / 13) |
|---|---|---|
| The grasp (index MCP 1.85) | 1.567 / −0.011 | 1.902 / −0.477 |
| Index MCP 1.7 | 1.567 / −0.013 | 1.878 / −0.477 |
| Index MCP 1.6 | 1.566 / −0.009 | 1.687 / −0.323 |
| Thumb swing 1.75 | 1.672 / −0.075 | 2.095 / −0.475 |
| Index straight | 1.567 / −0.015 | 1.634 / −0.293 |

**Readings.**

- **Every finger contributes.** Even with the index straight, the folding middle and ring fingers push the thumb
  roll.
- **The index does most of it.** With the block, the index folds to 1.77–1.78: the closing shifts the block
  6.7 mm in −y, so the index overlaps it by only about 6 mm and slides past its edge.
- **In PyBullet's geometry** (`design/clearance.json`): at index MCP 1.85 the index fingertip overlaps the thumb
  tip by 11.7 mm. With the index straight, the middle fingertip is 10.5 mm from it.
- **Not reproduced offline.** PyBullet with self-collision enabled shows no thumb contact in the lab grasp
  (`design/selfcol.jsonl`). Isaac's collision shapes for these links evidently reach further.
  **Correction (2026-12-19):** measured link by link at the zero pose, Isaac's collision shapes lie 1-4 mm inside
  PyBullet's bounds on every LEAP link, nowhere further
  ([comparison](../r58-allegro-grasp-margin-2026-12-19/README.md#is-isaacs-collision-geometry-different-collision)).
  The static shapes do not explain the contact; Isaac's contact behaviour remains the suspect.
- **Changes tried did not help.** Lower index targets and an index left out both lose the hold offline. Swinging
  the thumb further moves the conflict but does not remove it.
- **The cause.** The hanging thumb and the fingertips meet in the same space under the block. A different grasp
  family, or Isaac's own collision shapes in the design loop, would be needed.

## Also observed

**PyBullet thumb reading at Home.** On PyBullet the thumb swing measured 0.63 rad (Home 0), 2 s after the
articulation initialized and before any command (`thumb-pybullet.json`). The cause was not investigated; gravity
on the palm-down thumb before the hold engages is the likely one. Every cycle's thumb stage starts from wherever
the thumb is, and it did not affect any run.

**Isaac runtime build.** The Isaac runs used the runtime installed at 11:23 that day. It was built from a tree that
held Codex's uncommitted TIAGo options, a parked-wheel hold and position-drive scaling. Both are gated by contract
keys (`isaac_park_wheels`, `isaac_position_gain_scale`) that the LEAP contract does not set, so neither was active.

## Limits

- **Isaac.** 2/3; the finger–thumb contact remains (above).
- **Few runs.** Three runs per backend; one block, one pose, one fixture.
- **Narrow fixture.** The 12 mm post is narrow by design.
- **Design.** The grasp is designed, not planned.
- **Not compared with the hardware.** The source effort and the declared friction are not the real hand's.
- **No contact forces or sensing.** The pass is judged by truth; no contact forces are recorded, and the hand has
  no tactile sensing.
- **No MuJoCo bench.** The lab has no MuJoCo LEAP hand.
- **The PyBullet bridge models no self-collision.** The grasp was therefore never checked against finger–thumb
  contact on PyBullet.

## Files

- **Scripts.** `hand_cycle.py`, `run_case.sh`, `run_round.sh` (three runs per backend), `thumb_probe.py`,
  `run_thumb_probe.sh`.
- **Design.** `design/`: the offline harness, probes and every search with its results.
- **Results.** `results/` (the final round), `results/probes/`, `results/superseded-*/`.
- **Runtime.** The logs are on the SSD under `robot_lab_runtime/r58-leap-urdf-20261217`; their hashes are in
  `runtime-sha256.txt`. `progress.txt` is the run log.
