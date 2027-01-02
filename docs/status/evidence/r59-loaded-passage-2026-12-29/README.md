# Carrying a block through a doorway

On December 29 the RGB-D checker requested a real Nav2 transit to
`drop_table` on `mobile_fetch_lab_rooms` with the interlock probe enabled.
Both attempts used the working tree based on `310fcc02`. Each JSON file
records the source hashes, raw SSD report, model, commanded goals, actual
poses, costmap receipts and controller warnings. The two attempts used
different revisions of the passage planner.

- [TIAGo on MuJoCo](rooms2-tiago-mujoco.json) reached the staging point
  at the doorway. RPP predicted a collision on the crossing and Nav2
  aborted at y = 1.848 m. Both costmaps had accepted a hull extending
  0.529 m left and 0.300 m right. Centering the base in a 1 m opening
  left the arm over the edge. The planner now offsets the two Nav2 goals
  by half the difference between the two extents. It reverses the sign
  for southbound crossings and refuses a hull wider than the opening.
- [Stretch 3 on PyBullet](rooms2-stretch3-pybullet.json) used the offset
  goal at x = −0.540 m. Nav2 aborted during the turn away from pickup,
  before the first staging point. The controller reported a collision
  ahead. The next revision searches up to 20 cm farther along the
  reverse path for the turn with the most clearance from the table
  and wall. The measured footprint and collision checking stay active.

Both stopped with the load retained. Neither result qualifies a delivery.
Require successful entry and exit actions, fresh local and global footprint
receipts, final docking, placement, withdrawal and the interlock probe.

## Repeat with the loaded polygon and side-turn search

| Robot | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| TIAGo | [Crossing aborted](controls-tiago-mujoco.json) | [AMCL activation timed out](doors-tiago-pybullet.json) | [Crossing aborted](doors-tiago-isaac.json) |
| Stretch 3 | Outside this round | [Entry aborted](doors-stretch3-pybullet.json) | [Entry aborted](doors-stretch3-isaac.json) |

Shifting the targets changed the planned line. Nav2 still chooses its
own path between them. The controller stopped the four loaded motions.
The PyBullet TIAGo run never entered navigation.

## Crossing on an explicit path

The latest controller recomputes the payload outline after the arm
retracts. The entry still uses NavigateToPose. For the crossing it
sends FollowPath the line from entry to exit with samples at most 25 mm
apart. Terrain checks, both costmaps and controller collision checks
stay active. The delivery verifier requires successful entry and exit
with both costmaps confirming the load at each end. Recheck the two
actions separately from the final dock and release.

## December 29 delivery results

At `1a54a44c` the real RGB-D fetch of `fetch_block` to `drop_table` in
`mobile_fetch_lab_rooms` passed on [Stretch 3 PyBullet](passage-stretch3-pybullet.json),
[Stretch 3 Isaac](passage-stretch3-isaac.json) and [TIAGo Isaac](passage-tiago-isaac.json).
Each report has two successful doorway actions, both costmap confirmations,
a final docking handoff, withdrawal and the interlock probe.

[TIAGo MuJoCo](passage-tiago-mujoco.json) and [TIAGo PyBullet](passage-tiago-pybullet.json)
reached the entry and aborted at the exit with the loaded footprint retained.
Their bases stopped at y = 1.808 and 1.592 m respectively. The next revision
starts the straight segment earlier to allow 60 cm of alignment before the
leading edge of a long load reaches the partition when approach space permits.

## December 30 earlier alignment

[PyBullet TIAGo](lead-tiago-pybullet.json) delivered and withdrew after
both doorway actions succeeded. [MuJoCo TIAGo](lead-tiago-mujoco.json)
also crossed and docked, but the arm planner reported 2.1 mm of collision
at arm link 5. The next revision tries nearby locations on the same table
when the robot is asked to select the placement point. Each attempt starts
with the original grasp and must pass the complete collision and support
checks through retreat.

The [first nearby-placement run](activation3-tiago-mujoco.json) ended during
carry with Nav2 status 6. The alternate placement points remain untested.

The MuJoCo entry action succeeded 14 cm from the target. During the exit
action the controller predicted a collision four times before aborting.
TIAGo now uses a 38 cm pure pursuit lookahead in place of 60 cm so it
can steer toward the centreline sooner. At the configured 0.2 m/s this
still exceeds the one-second collision projection. Both costmap checks
and the loaded footprint remain required. Check the next run in `dec30/center`.

## December 31 TIAGo doorway

With [38 cm lookahead](center-tiago-mujoco.json), entry error fell to
4.98 cm. The base reached y = 1.8625 m but FollowPath predicted a collision.
[Allowing two seconds](refresh-tiago-mujoco.json) instead of 0.3 seconds
produced 21 consecutive collision warnings and the same abort. The longer
tolerance was reverted. Test a 2.5 cm local costmap grid with the original
3 cm padding and full payload polygon. Neither run tested placement.

With a 2.5 cm local costmap grid, [TIAGo on MuJoCo](fine-tiago-mujoco.json)
passed both loaded doorway actions. The final navigation action handed off
to direct docking. The arm placed the block and withdrew. The interlock
probe also passed. The head camera estimated the grasp, while simulator
poses still supplied the table and standoff. The GUI records this scope
under Navigation on `mobile_fetch_lab_rooms`.

[The repeat](fine2-tiago-mujoco.json) again cleared the doorway but failed
placement planning. All five points failed either support containment or
collision checks. TIAGo now tries additional IK seeds for arm joint 3
at ±0.35 rad from its measured value, within joint limits. Each candidate
retains the measured start, the attached object and the original tool
orientation. The planner still checks the entire route through retreat.

[The first alternate-seed trial](swivel-tiago-mujoco.json) aborted before
placement. The exit action predicted a collision and retained the loaded
footprint. The last AMCL sample differed from simultaneous ground truth
by 6.08 cm, including 5.77 cm in x. The robot then travelled another
9.44 cm before stopping. That travel is distinct from the localization
error and does not prove that stale localization caused the abort.
The TIAGo room overlay now tests 3 cm and 0.035 rad update thresholds,
120 beams and 7.5 cm hit sigma without changing the footprint.

[The AMCL run](room-amcl-tiago-mujoco.json) stopped at y = 1.822 m after
four collision warnings. The final pose update was 0.2 s old. Its
time-matched position error was 5.18 cm and travel after the update
was 2.4 cm. Fresher samples alone did not resolve the crossing. Neither
this attempt nor the previous one reached the alternate placement seeds.
For the next diagnostic capture the local costmap, loaded footprint,
scan and transforms together at the predicted collision.

### December 31 recorded doorway repeat

The [MuJoCo TIAGo repeat](costmap-tiago-mujoco.json) on
`mobile_fetch_lab_rooms` completed RGB-D pickup, loaded doorway travel,
simulator-assisted final docking, placement and verified withdrawal.
The interlock rejected the competing arm target. The two passage actions
succeeded and the final NavigateToPose was canceled for the docking handoff.
There were no controller warnings. The [recording index](costmap-bag.txt)
identifies 316 full local costmaps, 947 footprint messages, 924 scans and TF.
This is a successful comparison for future failures. The planner records
`rejected_placements` after a rejected candidate and `placement_ik_seed`
for alternate elbow solutions. Both are absent from this completed plan.
The first candidate succeeded. The preceding collision stops remain unexplained.

### January 1 evidence reconciliation

All 22 attempts archived here entered the support index, including the
PyBullet startup failure. [Source hashes](passage-sources.json) are grouped
by the individual report and its base revision. Each archived raw report
matched its recorded SHA-256 digest on the SSD.

| Robot | Simulator | Completed across revisions | Latest round |
|---|---|---:|---:|
| TIAGo | MuJoCo | 2/12 | 1/1 |
| TIAGo | PyBullet | 1/3 | 1/1 |
| TIAGo | Isaac | 1/2 | 1/1 |
| Stretch 3 | PyBullet | 1/3 | 1/1 |
| Stretch 3 | Isaac | 1/2 | 1/1 |

These are single successes for the newest indexed revision of each
combination. All used simulator-assisted docking. The separate TIAGo
laser experiment still needs its own result.

### January 2 laser startup

[TIAGo on MuJoCo](room-laser-tiago-mujoco.json) reached Home, then failed
the Nav2 readiness check. The lifecycle manager stopped progressing at
behavior server configuration. The launch log also contains Fast DDS
shared-memory errors. Their role in the stall is unknown. There are zero
task samples, so this run provides no docking or delivery result. The next
trial uses Cyclone DDS. The 116 preflight tests passed.

### TIAGo edge fits from recorded scans

[Offline measurements](tiago-edges.json) use the saved [December 31
MuJoCo bag](costmap-bag.txt) from the [assisted delivery](costmap-tiago-mujoco.json)
at `2997c012`. All 924 scans have an exact ground-truth timestamp match.
The estimator uses the laser, its static mount, the authored table and the
approach pose. Ground truth selects the observation windows and scores
the fits.

| Table | Stopped fits | Worst xy error | Moving fits | Worst xy error |
|---|---:|---:|---:|---:|
| Pickup | 109/109 | 0.771 mm | 14/14 | 4.533 mm |
| Drop | 51/51 | 0.093 mm | 19/19 | 1.631 mm |

Stopped samples are within 4 cm and 0.05 rad of the dock with translation
and rotation below 0.01 m/s and 0.01 rad/s. They require a frontal fit.
Moving samples are within 12 cm of the dock with either rate at or above
that limit. The calculation uses ideal simulator scans from one trajectory.
It does not establish a successful live laser-controlled delivery.

From the workspace root with ROS and the SSD environment sourced, reproduce
the calculation on the finalized bag with

```bash
PYTHONPATH="$PWD/src/robot_lab_utils:$PYTHONPATH" python3 \
  docs/status/evidence/r59-loaded-passage-2026-12-29/replay_tiago_edges.py \
  "$ROBOT_LAB_RUNTIME_ROOT/dec30/costmap/collision/collision_0.db3"
```
