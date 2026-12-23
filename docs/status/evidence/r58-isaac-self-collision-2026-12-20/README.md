# R5.8 / I8: the LEAP hand's Isaac failure, diagnosed, and an Isaac grasp (December 20, 2026)

**Status: implemented, experimental. LEAP Isaac 3/3, PyBullet 3/3; Allegro PyBullet 3/3 with margin, Isaac 3/3.** The
LEAP bench grasp now passes on both backends.
Isaac gets its own declared grasp (`leap_bench.BACKEND_GRASP_STAGES['isaac']`, chosen with `grasp_stages()`);
PyBullet keeps the December 17 grasp unchanged. December 17 had Isaac at 2/3, with the thumb roll pushed onto its
stop in every run.

**Correction (2026-12-23).** The PyBullet cycles here ran with Bullet's 1 kg for every link without an `<inertial>`:
5 kg too much on the LEAP bench, 2 kg on the Allegro bench. Both pass 3/3 again at the source mass
([source-mass round](../r58-hand-source-mass-2026-12-23/README.md)). The LEAP now has one grasp for both backends. The Isaac
results are not affected.

**What was wrong.** The December 17 receipt explained the Isaac thumb push as "the fingers press on the thumb",
seen "in the air". **Both are wrong:**

- **Isaac imports without self-collision**, and nothing pressed on the thumb in the air.
- **The "in the air" probe was not in the air.** The lab spawns the hand at lift 0.0, the grasp height, and holds it
  there until a lift command arrives. That probe never sent one, so it closed the grasp on the block.
- **On Isaac it is the grasp itself:** the three fingers folding to 1.85 drive the block 6-7 mm in -y into the
  thumb and force the thumb's swing and roll.

The December 19 correction ("Isaac's contact behaviour remains the suspect") is also superseded.

## What the importer does about self-collision (`self_contact_probe.py`)

**What the importer writes.** Isaac Sim 6.0.1's URDF importer (`allow_self_collision`, default False) writes only
`newton:selfCollisionEnabled = 0`, on the articulation root (`robot/payloads/Physics/physics.usda`). It never applies
`PhysxArticulationAPI`, so PhysX's `physxArticulation:enabledSelfCollisions` (schema default 1) is not authored.

**What PhysX does with it, measured.**

- **The probe.** A standalone headless Isaac probe imports the installed bench URDF as the runtime does: same
  importer settings, the contract's drives, the 0.35 rad/s servo slew and 60 Hz physics. It reports every contact
  between two of the hand's bodies.

| Run (no block) | Hand-hand contact pairs | Thumb swing / roll after the fingers fold |
|---|---|---|
| Import as is | none | 1.571 / -0.005 |
| Self-collision forced off | none | 1.571 / -0.005 |
| Self-collision forced on | index fingertip on the thumb tip, 0.27 N; index stops at 1.83 | 1.571 / -0.008 |

- **Reading.** As imported, the lab's Isaac robots do not collide with themselves. With self-collision forced on,
  the index does reach the thumb tip, but the thumb holds.
- **The geometry.** The same probe with the bench post and block added shows that at full lift (0.1) the hanging
  thumb's tip reaches z 0.2705, 9.5 mm below the block's top, on its near face. So even a probe at Home would not
  clear the block.
- **Not modelled.** The standalone probe has neither the lab's ROS-side servo layer nor its hand friction; with the
  block it knocked the block off its post (`results/leap-world.json`). The lab probe below is the one that counts.

## The lab probe with block truth (`lab_thumb_block_probe.py`)

**What it is.** The December 17 thumb probe, default path, through the lab articulation interface, now with the
block's pose from `/simulation/free_bodies` after each stage (`results/lab-isaac.json`, `results/lab-pybullet.json`).

| Backend | Lift at start | After the thumb stage | After the finger stage | Block shift |
|---|---|---|---|---|
| Isaac | 0.0 | 1.567 / -0.012 | **1.911 / -0.470**, joint_13 fault | 6.7 mm in -y, tilt 0.027 |
| PyBullet | 0.0 | 1.563 / 0 | 1.563 / 0 | 2.4 mm |

The thumb columns are swing / roll.

**Reading.** On PyBullet the thumb holds the block and stays put. On Isaac the fingers (0.95 N·m each, saturated
while closing) overpower the thumb (one 0.95 N·m servo) and push its roll onto the -0.47 stop. The fault trips 0.01
past it.

## An Isaac grasp, designed with Isaac in the loop

**Method.** Every case is a lab run on Isaac (`run_lab_probe.sh`, `run_cycle.sh`): one launch per case, 50-80 s
each.

**Screen** (closing only, `results/lab-screen-*.json`). Three settings were varied:

- which fingers close: all three, index + middle, or middle + ring;
- the thumb roll target: 0 or 0.3;
- the finger MCP target: 1.85 or 1.7.

| Close | MCP 1.85 | MCP 1.7 |
|---|---|---|
| All three, roll 0 | thumb 1.895 / -0.477, block 6.2 mm | thumb 1.569 / -0.006, block 0.2 mm |
| All three, roll 0.3 | 1.808 / -0.330, 4.1 mm | 1.566 / 0.241, 1.2 mm |
| Index + middle, roll 0 | 1.893 / -0.470, **fault** | 1.568 / -0.007, 0.2 mm |
| Middle + ring, roll 0.3 | 1.644 / 0.008, tilt 0.117 | 1.561 / 0.259, 1.2 mm |

Thumb values are swing / roll.

**Full cycles** (`results/cycles/`). These are the December 17 `hand_cycle.py`, unchanged, run through
`cycle_candidate.py`, which replaces the grasp stages.

| Grasp (all three fingers) | Isaac | PyBullet |
|---|---|---|
| MCP 1.7, roll 0.3 | **3/3**: rise 49.8-49.9 mm, tilt 0.004-0.008, release 0.5-0.6 mm, thumb untouched | 0/1: the block dropped |
| MCP 1.7, roll 0.15 | 1/1, tilt 0.070 | 0/1, dropped |
| MCP 1.72, roll 0.15 | 1/1, tilt 0.019 | 0/1, dropped |
| MCP 1.7, roll 0 | 2/2, rise only 44.8-45.6 mm | 1/2: hold tilt 0.327 |
| MCP 1.72, roll 0 | 1/1, thumb on its stop | 1/1, tilt 0.114 |
| MCP 1.75 or 1.78, roll 0 | 1/1 each, thumb on its stop | — |
| Middle + ring 1.85, roll 0.3 | 0/1: hold tilt 0.285 | — |

**Why two grasps.** No common grasp held on both backends with margin:

- **PyBullet:** any thumb roll drops the block.
- **Isaac:** roll 0 with an MCP target of 1.72 or more puts the thumb on its stop.

The lab therefore declares one grasp per backend. This is a simulation choice, not a property of the hand.

## Final round (`run_round.sh`)

**How it ran.** Three cycles per backend, each closing the installed module's `grasp_stages(simulator)`. The
installed `leap_bench.py` equals the source (`results/round-leap-bench.sha256`).

| Run | Grasp | Rise | Hold slip | Hold tilt | Shift while closing | Release motion | Thumb swing / roll | Result |
|---|---|---|---|---|---|---|---|---|
| Isaac 1 | Isaac | 49.8 mm | 0.0 mm | 0.005 rad | 1.2 mm | 0.3 mm | 1.565 / 0.246 | **passed** |
| Isaac 2 | Isaac | 49.8 mm | 0.0 mm | 0.005 rad | 1.2 mm | 0.5 mm | 1.565 / 0.247 | **passed** |
| Isaac 3 | Isaac | 49.8 mm | 0.0 mm | 0.005 rad | 1.2 mm | 0.5 mm | 1.566 / 0.241 | **passed** |
| PyBullet 1 | bench | 50.0 mm | 0.1 mm | 0.047 rad | 2.5 mm | 1.5 mm | 1.566 / 0 | **passed** |
| PyBullet 2 | bench | 50.0 mm | 0.1 mm | 0.047 rad | 2.5 mm | 1.5 mm | 1.566 / 0 | **passed** |
| PyBullet 3 | bench | 50.0 mm | 0.1 mm | 0.049 rad | 2.3 mm | 1.6 mm | 1.564 / 0 | **passed** |

**Against December 17 on Isaac.**

- That round had a 6.1-6.8 mm shift while closing, a release motion of 3.7-4.4 mm and the thumb roll at -0.474 to
  -0.477.
- Now the shift is 1.2 mm, the release motion 0.3-0.5 mm, and the thumb stays where it is commanded.
- PyBullet repeats its December 17 numbers on the current tree.

## Allegro: a PyBullet grasp with margin

**What changed.** The same per-backend pattern now serves the Allegro bench.

- **PyBullet** now uses the December 19 flatter grasp (`allegro_bench.BACKEND_GRASP_STAGES['pybullet']`): finger middle
  and distal 0.4, thumb 0.8/0.4/1.2/1.2. Offline it held 10 of 15 placements, against 6 for the December 10 grasp.
- **Isaac** keeps the December 10 grasp; the flatter grasp had failed there 0/3.

**The round** (`run_allegro_round.sh`). Three cycles per backend from the installed module (`grasp_stages`;
`results/allegro-round-bench.sha256`), through `hand_cycle.py`, which adds the settled-release check the December
10 `allegro_cycle.py` did not have.

| Runs | Grasp | Rise | Hold slip | Hold tilt | Shift while closing | Release motion | Result |
|---|---|---|---|---|---|---|---|
| PyBullet 1-3 | PyBullet | 49.8-50.0 mm | 0.0 mm | 0.076-0.079 rad | 4.9-5.0 mm | 1.7 mm | **3/3** |
| Isaac 1-3 | December 10 | 49.9-50.1 mm | 0.0 mm | 0.051-0.054 rad | 5.7 mm | 1.8-1.9 mm | **3/3** |

**Margin.** The PyBullet hold tilt was 0.12-0.14 rad with the December grasp, against the 0.15 limit.

## Source identity

- **Revision.** HEAD `3e9ca09c` plus a worktree diff (`round-worktree.diff` on the SSD, hashed in
  `runtime-sha256.txt`). The Allegro round ran at `b3613027` plus the `allegro_bench.py` change and the same Codex
  worktree (`allegro-round-worktree.diff`).
- **My changes.** `leap_bench.py` and `test_leap_bench.py`.
- **Codex's uncommitted F100 work** in the adapter, bringup, GUI and map files. It includes `simulated_robot.launch.py`,
  which is symlink-installed and so was live. Its hunks change only the Harmonic F100 display maps and the
  pick-place Nav2 timer, not the bench hands.
- **Installed packages.** `isaac_runtime.py`, `isaac_spawner.py` and `urdf_articulation.py` equal HEAD. The probes
  before the final round ran on the same installed packages, with the unchanged December 17 bench module.

## Limits

- **One fixture.** One block, one pose, friction 1.0; no placement variation was run on Isaac (the December 17
  offline variants were PyBullet only).
- **Not a common grasp.** Each backend runs its own declared grasp.
- **A narrow PyBullet margin around the bench grasp.** Small changes to it drop the block on PyBullet.
- **The standalone probe is not the lab.** It is a diagnostic only.
- **Allegro.** Its Isaac differences (December 19) were not re-examined in the lab probe; the Allegro also runs one
  grasp per backend.

## Files

- **Scripts.**
  - `self_contact_probe.py` and `run_probe.sh`: standalone Isaac.
  - `lab_thumb_block_probe.py` and `run_lab_probe.sh`: the lab probe with block truth, and the screen.
  - `cycle_candidate.py` and `run_cycle.sh`: full cycles with a candidate grasp; `cycle_candidate.py --simulator
    <isaac|pybullet>` runs the bench's declared grasp for that backend.
  - `run_round.sh`: the LEAP final round; `run_allegro_round.sh`: the Allegro round (`HAND=allegro run_cycle.sh`).
  - `queues/`: every queue as run.
- **Results.**
  - `results/`: probes and the screen.
  - `results/cycles/`: every cycle.
  - `results/misplaced/`: standalone runs set up wrongly (root at the origin, the first step at lift 0, the lift
    sagging without feedforward), kept.
- **Runtime.** Logs are on the SSD under `robot_lab_runtime/r58-isaac-self-collision-20261220`; their hashes are in
  `runtime-sha256.txt`. `progress.txt` is the run log, including the first two probes that failed without the
  runtime's `LD_PRELOAD`.
