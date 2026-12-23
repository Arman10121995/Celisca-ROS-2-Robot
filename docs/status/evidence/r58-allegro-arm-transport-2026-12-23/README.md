# R5.8 arm transport: the Allegro hand on Isaac and PyBullet with one grasp (2026-12-23)

**Result: Isaac 3/3 and PyBullet 3/3.** The Allegro hand on the Franka FER picks the 50 mm, 100 g block off one post,
carries it 0.3 m to a second post, releases it and returns home, judged by simulator truth. On Isaac it could not do
this [on December 21](../r58-arm-transport-2026-12-21/README.md) (0/1). It took a new grasp and a fix in the transport
runner.

Implemented, experimental; no physical qualification. The robot is `asset_allegro_fer`, identity `9ab6d74a`, unchanged.

## The grasp

The bench grasp on Isaac curls the middle finger under the block once the post is gone, so no straight set-down clears
the post. [`allegro_transport`](../../../../src/robot_lab_utils/robot_lab_utils/allegro_transport.py) puts nothing
under the block: the thumb swings in unflexed, the three fingers fold straight down past the far face, then the thumb
flexes and squeezes. Both backends use it. The bench keeps its own grasps.

It was searched offline in PyBullet at the source mass, over block placement ±3 mm and friction 0.5 and 1.0. It held 17
of 18 variants with the hand's links colliding with each other, and 17 of 18 without (`design/`).

## The runner dropped the block

With the new grasp PyBullet passed at once. Isaac grasped, lifted and held, then dropped the block when the arm set
off, three times (`isaac-1`, `isaac-closing-1`, `isaac-trace-1`).

- **First guess, wrong:** that the reduced carrying grip was too weak. `--carry-grip closing` keeps the full squeeze
  and dropped it as well.
- **Cause:** the articulation interface holds every joint at its *measured* angle after 0.5 s without a heartbeat. The
  runner sent none while it planned the transfer, 2.6 s here. Holding the measured angle removes the squeeze. The trace
  shows the block already falling at the first step after planning.
- **Fix:** `Cycle.plan` runs each planner on a worker thread while the runner keeps the heartbeat going. The watchdog
  is unchanged.

The LEAP and Shadow transports had passed with the same gap.

## The round on the fixed runner

| Run | Grasp shift (10 mm) | Rise (50 ± 10 mm) | Hold tilt (0.15 rad) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Result |
|---|---|---|---|---|---|---|---|
| heartbeat-isaac-1 | 1.6 mm | 50.8 mm | 0.062 | 0.6 mm | 4.2 mm | 2.0 mm | pass |
| heartbeat-isaac-2 | 4.3 mm | 50.6 mm | 0.049 | 0.2 mm | 2.7 mm | 2.8 mm | pass |
| heartbeat-isaac-3 | 2.4 mm | 50.9 mm | 0.058 | 0.8 mm | 3.9 mm | 2.4 mm | pass |
| heartbeat-pybullet-1 | 1.9 mm | 51.7 mm | 0.054 | 0.2 mm | 0.4 mm | 0.7 mm | pass |
| heartbeat-pybullet-2 | 1.9 mm | 51.8 mm | 0.054 | 0.2 mm | 0.4 mm | 0.7 mm | pass |
| heartbeat-pybullet-3 | 1.9 mm | 51.1 mm | 0.037 | 0.2 mm | 0.6 mm | 1.1 mm | pass |

The planner sets the block down 4 to 6 mm sideways of the post's centre, to keep the hand clear of the post.

The LEAP and Shadow transports were repeated once per backend on this runner and pass on both
([LEAP](../r58-leap-arm-transport-2026-12-23/README.md#recheck-with-the-heartbeat-kept-during-planning),
[Shadow](../r58-shadow-arm-transport-2026-12-23/README.md#recheck-with-the-heartbeat-kept-during-planning)).

## From the GUI

`scripts/qualify_hand_transport_gui.py` opens the real window on a virtual display, selects the robot, its map and
Display, presses Run and then **Run transport** (`run_gui.sh`). One run each:

| Run | Result |
|---|---|
| Allegro, PyBullet | pass: block moved 306 mm, set down 0.6 mm from its target |
| Allegro, Isaac | pass: 303 mm, 2.7 mm |
| LEAP, PyBullet | pass: 302 mm, 0.5 mm |
| Shadow, PyBullet | pass: 304 mm, 0.5 mm |
| Allegro, PyBullet, **Stop transport** during the carry | pass: the cycle ended and no joint moved more than 0.00005 rad afterwards |

After each full cycle the panel refused a second run, as intended. The LEAP and Shadow were not run from the GUI on
Isaac. The stop run judges the arm only: a stopped hand holds its measured angles, so it may drop the block.

## Limits

- One block, one pair of posts, one speed.
- The carried block hangs in friction between thumb and fingers, so any pause in commands of more than 0.5 s can drop
  it. The LEAP's fingers reach under its block.

## Files

- `run_case.sh <simulator> <tag> [cycle options]`, `run_gui.sh`, `results/` (`gui-*` from the window),
  `progress.txt`, `design/`.
- `--trace FILE` on `scripts/hand_transport_cycle.py` records the block and every joint at each step.
- Logs: `/workspace/molar/robot_lab_runtime/r58-allegro-transport-20261223/lab/`.
