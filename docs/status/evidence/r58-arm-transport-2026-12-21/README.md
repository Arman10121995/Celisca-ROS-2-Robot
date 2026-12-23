# R5.8 arm transport: a bench hand carried by the Franka FER arm (2026-12-21)

**Result: PyBullet 3/3, Isaac 0/1.** The bench Allegro hand now rides on an arm: the Franka FER (the
Panda) picks the bench block off one post, lifts it, carries it 0.3 m to a second post, sets it down, releases it
and returns home, judged by simulator truth. On PyBullet the full transport passes. On Isaac the grasp, the lift, the
hold and the carry pass with the bench's Isaac grasp, but no set-down onto a post clears its hooked middle finger:
an Isaac transport grasp remains.

Implemented, experimental; no physical qualification. The provisioned robot is `asset_allegro_fer`, identity
`9ab6d74a`.

**Correction (2026-12-23).** Two faults in how this round was measured; its numbers stand as recorded.

- PyBullet gave the robot 3 kg too much (Bullet's 1 kg for each of three links without an `<inertial>`), and the
  planning model used visual instead of collision meshes for 9 links. Repeated without either fault
  ([source-mass round](../r58-hand-source-mass-2026-12-23/README.md)).
- The runner took the arm for settled as soon as it was within 3 mrad of its target, even while it still swung through
  it. It now waits until the arm stands still
  ([finding](../r58-shadow-arm-transport-2026-12-23/README.md#the-arm-was-sampled-while-it-still-swung)).

## What was built

- **The arm, from Franka's own data.** `robot_lab_utils/franka_fer.py` writes the FER URDF from the pinned
  franka_description 2.9.0 (Apache-2.0; new catalog source `franka_description`): its `robots/fer` kinematics, joint
  limits, inertials and URDF damping and friction, its visual DAE and collision STL meshes, the flange `fer_link8`
  0.107 m along `fer_link7`, no gripper. The xacro is not executed; the YAML is read as data and the chain the macro
  writes is rebuilt.
  - The lab's robot-assets Panda (`asset_franka_panda_panda`) was not reused: the November 15 audit left its licence
    unresolved. Its collision meshes for links 0-7 are byte-identical to Franka's, but it has older inertials and
    joint 4 upper +0.0698 rad (Franka: -0.0698).
- **The mount.** `robot_lab_utils/hand_arm.py` composes the arm and one bench hand, prepared exactly as on its bench
  (`hand_bench.prepared_hand`, `friction_blocks`). A 10 mm, 0.2 kg lab adapter plate on the flange has its frame
  turned half a turn about x, so with the flange pointing down the plate is level and the hand hangs from it in its
  bench orientation. The bench module declares where its root sits under the plate (`allegro_bench.ARM_MOUNT_XYZ`:
  the palm's back centred on the plate). A bench grasp then keeps its pose to the block when the arm puts the plate
  where the bench lift held the hand (`hand_arm.adapter_offset`, from `allegro_bench.BENCH_BLOCK`). Lab adapter, not
  the vendor mount.
- **The contract.** Arm servos follow the lab rule from the source limits (kp 40 x effort, kd 8 x sqrt(effort),
  0.35 rad/s: the installed Panda's servos), home is Franka's `ready` pose; the hand keeps its bench servos, home and
  grip joints, and the Isaac armature if its bench declares one.
- **The planner.** `robot_lab_mujoco/hand_transport.py` plans the arm only, on the arm planner's MuJoCo kinematics
  and collision scene (`arm_pick_place.ArmScene`), with the adapter level throughout: approach, straight descent,
  (the hand closes), lift 50 mm, clear to 120 mm, carry, lower, (the hand opens), raise, home. The lift is planned
  from the measured finger angles, the transfer from the measured hand and block after the hold, the departure from
  the released block. Rules for a dexterous hand:
  - only the hand against the arm counts among robot-robot contacts (the closed grasp folds fingers onto each other);
  - the fingers may touch the object only while they hold it and on the straight raise off it;
  - the hand may touch the pick support on the lift and the clear (fingers that wrap below the block press on its
    post, as on the bench), never the place support on the way down;
  - the set-down searches up to 10 mm across the place support, nearest first, for a point where the hand keeps
    3 mm from it all the way down and the block's centre stays 5 mm inside the support's top;
  - routes home or to the approach fall back to straight, level moves when a joint move would tilt the hanging hand
    through the scenery.
- **The runner.** `scripts/hand_transport_cycle.py` executes the plan through the lab articulation interface only and
  judges it by truth (checks below). Every arm target carries a bounded steady-state bias learned at home and at each
  stage end (at most 0.05 rad, inside the source bounds). The lift and the hold keep the bench grasp's closing
  targets. For the transfer, a finger that rested on the pick post at the grasp (`hand_transport.support_fingers`)
  targets its angles measured after the hold plus at most 0.05 rad; the other fingers keep their closing targets.
- **The fixture.** `allegro_fer_transport`: the arm at the origin, two 30 mm posts 0.2 m tall at (0.45, -0.15) and
  (0.45, 0.15), the bench's 50 mm, 100 g block on the first (registered in `sim_maps.yaml` and the environment
  registry).
- **Provisioning.** `scripts/provision_hand_arm.py allegro` (both licences checked and copied; receipt lists both
  sources).

## Checks

| Check | Pass when |
|---|---|
| grasp | the block moves less than 10 mm while the hand closes |
| lift | the block rises 50 mm +- 10 mm |
| hold | over 3 s held still it moves less than 10 mm and tilts less than 0.15 rad |
| carry | over the place post it is still lifted (40 mm or more) and within 15 mm of the carried position |
| placed | lowered, within 5 mm of its start height and 10 mm of its place (the planner's set-down offset included) |
| release | opening and raising move it less than 5 mm, it stays upright (0.15 rad), and 3 s later it has not moved |
| home | the arm returns home within 0.05 rad |

## The round (`run_round.sh`)

The round recorded the source files the runner imports (`results/round-sources.sha256`), then ran three PyBullet
cycles and one Isaac cycle with the declared defaults.

| Run | Grasp shift | Rise | Hold tilt (0.15) | Carry error (15 mm) | Set-down offset | Placed error (10 mm) | Release motion (5 mm) | Transport | Home | Result |
|---|---|---|---|---|---|---|---|---|---|---|
| pybullet-1 | 4.9 mm | 50.0 mm | 0.074 rad | 0.6 mm | +6 mm x | 1.1 mm | 1.9 mm | 0.301 m | 2.0 mrad | pass |
| pybullet-2 | 4.9 mm | 49.8 mm | 0.076 rad | 0.7 mm | +8 mm x | 1.2 mm | 2.0 mm | 0.301 m | 0.3 mrad | pass |
| pybullet-3 | 4.8 mm | 49.8 mm | 0.073 rad | 0.5 mm | +8 mm x | 1.2 mm | 1.8 mm | 0.301 m | 0.3 mrad | pass |
| isaac-1 | 15.1 mm | 48.0 mm | 0.173 rad | - | none clear | - | - | - | - | fail: grasp, hold, no set-down |

- PyBullet: no articulation fault. The only hand joint 0.1 rad off its target was the middle finger's middle joint
  during the lift (-0.013 against its 0.4 closing target: the post stops it), and the middle finger rested on the pick
  post at every grasp. The transfer took 3.1-5.1 s to plan (the set-down search).
- Isaac: the close shoved the block 15.1 mm (tries 7 and 11: 13.7 and 11.6 mm) and the lifted block tilted 0.173 rad
  (tries 7 and 11: 0.085 and 0.059), so the bench's Isaac grasp is also less repeatable on the arm than on the bench
  (shift 5.2 mm there). No set-down within 10 mm cleared the place post with the middle finger's grip, and the
  cycle stopped there with the block held.

## How the rules were found (`results/try-*.json`)

Fifteen PyBullet and eleven Isaac development cycles, each judged as above; every report keeps each hand joint's
extremes per phase and the first arm pose at which a hand joint was pushed 0.1 rad off its target.

| Tries | Found | Change |
|---|---|---|
| pybullet-1, -2 | A joint move from home dips the hanging hand into the pick post; a carry 50 mm up drags the ring fingertip, which wraps below the block, across it | level the adapter, then straight moves; clear to 120 mm before the carry |
| pybullet-4 to -6 | The first full transports (0.296 m): the middle finger's middle joint, stopped by the post at -0.01 against 0.4, crept on through the long carry, curled its tip under the block and came down on the place post (MCP 1.56 -> 1.02 rad); opening then tripped its bound | hold such a finger near its measured angles |
| pybullet-7, -8 | The held finger still met the place post's edge: the planner's "may touch the support" allowance on the lower hid it | a clear set-down search, no hand contact with the place support |
| pybullet-9, -10 | Home faulted the index finger: the joint move tilted the open hand 49 deg through the just-released block, which the planner allowed because fingers could always touch the object | fingers touch the object only while holding it |
| pybullet-11, -12 | The palm sits 2 mm over the block at the grasp (route clearance 15 mm); the direct home move now refused | the descent checks penetration only; a level route home |
| pybullet-13, -14 | Passes; the carry sample was taken while the arm still lagged 8 mrad, and the set-down tolerated ArmScene's 2 mm penetration | settle to 3 mrad; 3 mm set-down clearance |
| isaac-1 | The Isaac arm settles 3.5-7 mrad short under the hand's weight | the bounded steady-state bias |
| isaac-2 to -4, -6 | With the bias the palm no longer pushes the block on the way down (it moved 3.7 mm before). Holding stopped joints at their measured angles from the first lift step froze the thumb, which squeezes the block, or the middle finger: the block tilted 0.31-0.34 rad or fell | lift and hold on the closing targets |
| isaac-7, -9 | Lift 50.6 mm, hold tilt 0.085 rad. Freezing the middle finger after the hold dropped the block (on Isaac that finger opposes the thumb); with 0.05 rad of squeeze it creeps under the block and no set-down within 10 mm clears the place post | - |
| isaac-8, -10 | 12 mm posts still leave the curled middle fingertip over the post; a slotted two-rail support leaves it a slot, but unstopped it hooks under the block and the thumb shoved the block 28 mm off | the 30 mm post kept: this grasp needs the middle finger stopped by the post's side |
| isaac-11 | With every closing target and the hand allowed onto the place post, as the bench returned onto its post: lift 51.4 mm, hold tilt 0.059 rad, carry error 0.6 mm; the lower stalled 0.065 rad short on the post and opening flung the block 0.29 m (grasp shift 11.6 mm also over the limit) | - |

What the Isaac tries show: the bench Allegro grasp on Isaac pinches the block between the thumb and the middle
finger, whose tip hooks below the block's far edge and against the post. It carries well, but it cannot set the
block down on a post without the post under that fingertip. An Isaac transport grasp, or one grasp for both
backends, remains (the I8 "common grasp" item).

## Files

- `run_case.sh` (one cycle; `CYCLE_ARGS` passes runner options), `run_round.sh` (the round),
  `results/round-sources.sha256` (the source files the runner imports from `src`, and the commit).
- `results/pybullet-*.json`, `results/isaac-*.json`: the round; `results/try-*.json`: the development cycles
  (try-pybullet-3 printed no report: the runner failed to serialise a numpy bool, then fixed). `progress.txt` lists
  every cycle with its options and robot identity.
- The run logs are in `/workspace/molar/robot_lab_runtime/r58-arm-transport-20261221/`, with the kinematic checks
  used between cycles (`compose_check.py`, `plan_check.py`, `tip_check.py`, `place_search_check.py`,
  `place_offsets.py`, `stray_check.py`, `finger_post_check.py`).

## Host note

Every build, test, kinematic check and lab cycle took the physics lock. Codex's F100 runs held it before and
between them.
