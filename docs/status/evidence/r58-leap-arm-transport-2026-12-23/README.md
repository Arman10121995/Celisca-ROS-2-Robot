# R5.8 arm transport: the LEAP hand carried by the Franka FER, with one grasp for both backends (2026-12-23)

**Result: Isaac 6/6 and PyBullet 3/3 on the final runner.** The bench LEAP hand rides on the Franka FER, which picks
the 40 mm, 100 g bench block off one support, carries it 0.3 m to a second one, releases it and returns home, judged by
simulator truth. PyBullet and Isaac use the same grasp, which replaces the two per-backend LEAP grasps.

Implemented, experimental; no physical qualification. The provisioned robot is `asset_leap_fer`, identity `2b680570`,
17.129 kg.

## What was built

- **One LEAP grasp (`leap_bench.GRASP_STAGES`).** The thumb swings in unflexed, the fingers fold to 1.7, and only then
  does the thumb flex and squeeze. The December 17 PyBullet grasp had been designed on a hand with 5 kg too much
  ([source-mass round](../r58-hand-source-mass-2026-12-23/README.md)). At the source mass it drives joints past their
  bounds, and its flexed thumb pushes the block. Offline at the source mass (`design/`, block +-3 mm, friction 0.5 and
  1.0) the two-stage candidates held 1-11 of 18 variants and this one 18 of 18 (worst tilt 0.113 rad, shift 4.6 mm).
- **A side exit (`hand_transport` `side_exit`, `leap_bench.SIDE_EXIT`).** The closed fingertips hang 82 mm below the
  block, inside its footprint, so the support cannot pass them vertically. The hand slides 30 mm x and 100 mm y as it
  lifts, and enters the place support the same way. A straight lowering is refused by the planner (tested).
- **The fixture.** `leap_fer_transport`: a plate on a thin stem at each place, so the stem passes between the thumb and
  the fingers.
- **Provisioning.** `scripts/provision_hand_arm.py leap`.

The arm, mount, planner and checks are those of the
[December 21 round](../r58-arm-transport-2026-12-21/README.md).

## The round on the final runner

Run by `../r58-shadow-arm-transport-2026-12-23/run_rest_round.sh`.

| Run | Grasp shift (10 mm) | Rise (50 +- 10 mm) | Hold tilt (0.15) | Carry error (15 mm) | Placed error (10 mm) | Release motion (5 mm) | Transport | Result |
|---|---|---|---|---|---|---|---|---|
| rest-isaac-1 | 1.5 mm | 50.1 mm | 0.035 rad | 0.1 mm | 0.7 mm | 0.9 mm | 0.302 m | pass |
| rest-isaac-2 | 1.5 mm | 50.0 mm | 0.030 rad | 0.3 mm | 1.1 mm | 1.1 mm | 0.302 m | pass |
| rest-isaac-3 | 1.5 mm | 50.1 mm | 0.032 rad | 0.2 mm | 1.2 mm | 1.2 mm | 0.302 m | pass |
| rest-isaac-4 | 1.4 mm | 50.1 mm | 0.032 rad | 0.3 mm | 1.1 mm | 1.0 mm | 0.302 m | pass |
| rest-isaac-5 | 1.4 mm | 50.1 mm | 0.031 rad | 0.4 mm | 1.7 mm | 2.1 mm | 0.301 m | pass |
| rest-isaac-6 | 1.4 mm | 50.1 mm | 0.031 rad | 0.1 mm | 1.4 mm | 1.4 mm | 0.302 m | pass |
| rest-pybullet-1 | 0.6 mm | 50.1 mm | 0.018 rad | 0.2 mm | 0.5 mm | 0.5 mm | 0.302 m | pass |
| rest-pybullet-2 | 0.6 mm | 50.1 mm | 0.017 rad | 0.2 mm | 0.5 mm | 0.5 mm | 0.302 m | pass |
| rest-pybullet-3 | 0.6 mm | 50.1 mm | 0.017 rad | 0.2 mm | 0.5 mm | 0.5 mm | 0.302 m | pass |

No articulation fault; the hold moved the block less than 0.05 mm; home within 0.1 mrad; set-down offset 2 mm in y in
every cycle.

The first round (`results/{pybullet,isaac}-*`) also passed, 3/3 on each backend, but on a runner that did not wait for
the arm to [stand still](../r58-shadow-arm-transport-2026-12-23/README.md#the-arm-was-sampled-while-it-still-swung).
Its numbers are close to these (hold motion up to 0.5 mm on Isaac).

## Recheck with the heartbeat kept during planning

The runner used to go silent while it planned, so the watchdog held the fingers at their measured angles
([Allegro round](../r58-allegro-arm-transport-2026-12-23/README.md#the-runner-dropped-the-block)). One run per backend on
the fixed runner:

| Run | Grasp shift | Rise | Hold tilt | Carry error | Placed error | Release motion | Result |
|---|---|---|---|---|---|---|---|
| heartbeat-isaac-1 | 1.5 mm | 50.1 mm | 0.033 rad | 0.6 mm | 0.8 mm | 0.9 mm | pass |
| heartbeat-pybullet-1 | 0.6 mm | 50.1 mm | 0.017 rad | 0.2 mm | 0.6 mm | 0.6 mm | pass |

## Development cycles (`results/try-*.json`)

| Try | Found | Change |
|---|---|---|
| pybullet-1, -2 | Failed on a robot that Bullet had made too heavy | the source mass is declared and checked at import |
| pybullet-3 | At the source mass the old grasp shoved the block | the three-stage grasp |
| isaac-1 | Passed with the previous Isaac grasp | - |
| pybullet-4, isaac-2 | Passed with the common grasp | the round |

## Files

- `run_case.sh`, `run_round.sh` (first round), `results/`, `progress.txt`, `design/` (offline search: `sweep`,
  `robust` for two-stage candidates, `search3` for the three-stage grasp).
- Run logs: `/workspace/molar/robot_lab_runtime/r58-leap-arm-transport-20261223/`.
- Bullet prints "Bad inertia tensor properties, setting inertia to zero" for `fer_link4`. The value is Franka's own
  and was left as published.

## Host note

Every build, test, check and cycle took the physics lock.
