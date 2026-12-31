# Agent Handoff Protocol

December 31. See [current results](status/CURRENT_STATUS.md). Check
`systemctl --user list-units 'lab-dec31*'` and the physics lock before trials.
Under `$ROBOT_LAB_RUNTIME_ROOT`, inspect the following in order.

- Oomwoo run 1 completed with 94.0% and 6.4 cm dock error. Check
  `dec30/rooms-repeat` for runs 2 and 3. Use progress JSON while running.
  After both jobs exit, run `python3 docs/status/evidence/repeats-2026-12-29/collect_rooms.py`.
  Preserve any failures. Only query SQLite after recording stops.
- Gazebo F100 can 13 lost contact during lift. Check `dec30/f100d-tests.log`
  and `f100-laser-20261223/gz-can14` for the 2000 Hz comparison.
  Use `python3 "$ROBOT_LAB_RUNTIME_ROOT/f100-laser-20261223/extract-room.py" gz-can14`
  on this host after the GUI report completes. Review every carry and release check.
- MuJoCo TIAGo crossed twice with the finer grid. The second delivery
  failed at placement. The alternate-seed trial stopped during carry. The AMCL trial
  `dec30/room-amcl` also aborted. Record the local costmap, loaded footprint,
  scan and transforms together to diagnose the collision warning.
  Confirm withdrawal, interlock, both costmap receipts and loaded actions.
  Keep the simulator-assisted docking label until a sensor-only run passes.
- `dec30/gui-refresh/tests.log` covers the new room badges and progress snapshots.
- Go2 r1 lost 11 hill successes. Keep deployed weights and retain both sets of reports.
- Mobile Fetch is registered on MuJoCo, PyBullet and Isaac for Display.
- Centipede trim passed only the Gazebo rough relief pair. Check
  `dec30/precision` for the finer stance solver tests and four pairs.

Do not change an active controller or start a duplicate session.

For F100 require both costmap confirmations, encoder monitoring,
placement and withdrawal. For the two-room lab retain action statuses
and the actual loaded outline. For local Fetch require both speed
directions and both zero-speed intervals on all three rolls. Retain the
existing fixed-base registrations and historical receipts.

December 23 F100. For the [short can](tutorials/myagv-pro.md#try-the-short-can)
use the command below with `--map mobile_fetch_lab_f100_can_walled` and
`--pick-place fetch_can drop_table`. Keep separate evidence per payload.
Look for `approach_tf` on arrivals, followed by `laser_alignment`. In
PyBullet check that the first angle is `-pi + pi/640` and the forward
beams straddle zero. [Two runs with an axial beam](status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-centerline-dropout)
lost the complete drop-table edge. Do not interpolate absent returns.

December 21 F100. For the [laser docking run](status/evidence/r143-pro630-f100-2026-11-20/README.md#laser-docking-in-navigation)
use `scripts/qualify_urdf_arm_gui.py` with `--experimental --simulator mujoco
--mode nav --map mobile_fetch_lab_f100 --robot asset_elephant_myagv_pro_pro630_f100
--pose-source rgbd --pick-place fetch_block drop_table --task-timeout 840`
and a fresh SSD output directory. Both arrival records must have distinct
laser scans, a matching table name and a measured error. Check the loaded
Nav2 handoff and withdrawal separately. To check the extended controller,
use `mobile_fetch_lab_f100_walled` and compare the two `start_distance_m`
fields and the separate `carry_laser_backoff` and `clear_laser_backoff`
records with the [walled run](status/evidence/r143-pro630-f100-2026-11-20/README.md#walled-approach-and-reverse-travel).
For Gazebo use Display, one
Sensors system and the system Python protobuf bindings via `python3 -s`.
Keep the follower interlock when adjusting contact control.

December 21 F100 Isaac. For [overhead Display pickup](status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-isaac)
use the open room, `--pose-source rgbd --simulator isaac --mode display`
and `--task-timeout 1500` with the GUI command below. The successful
run on `e057ce19` took 1,029.18 s. Check that the alignment stages
use `alignment_target_source: rgbd`. The ROS bridge reuses the second
Isaac render slot for `/pickup_camera`. The wrist and overhead profiles
are mutually exclusive. Preserve the separate primary camera and keep
the aligned collision plan tied to the observed pose.

December 21 F100 MuJoCo. The [dual camera runs](status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-mujoco)
completed Navigation in both short-block rooms and Display in the
walled room. Use the same qualification command below with
`--simulator mujoco` and `MUJOCO_GL=egl`. Check the two optical
frames, the three-frame estimate, loaded action and withdrawal.
Keep the saturation override specific to MuJoCo. The GUI appends
these measurements to the provisioned Display and Navigation runs.
The open F100 room now has a robot-specific AMCL overlay in
`src/robot_lab_localization/config/robots/asset_elephant_myagv_pro_pro630_f100/`.
Rebuild that package, confirm `/amcl` uses `beam`, and compare matched
samples during carry separately from handoff. The MuJoCo rerun
measured 11.1 mm median during carry and 6.2 mm at handoff.

December 21 F100 PyBullet. Start in **PyBullet → Navigation → Mobile
fetch lab → Short block for F100 · walled room**. Enable experimental
workflows and see the [room comparison](status/evidence/r143-pro630-f100-2026-11-20/README.md#december-21-pybullet-navigation).
Both short-block rooms passed with simulator object poses. The
[overhead pickup](status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-pybullet)
also passed in the walled room on `506396de`. Preserve the 1 N minimum
on each pad at closure. The [open-room camera delivery](status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-open-room-delivery)
passed on `5890a518` with an 8.0 mm handoff error. Preserve the object
pose update per odometry tick and the simulation-time ramp. Keep the
455 mm pickup distance, steady command timer and 60 passive roller
contact anchors scoped to PyBullet Navigation. To measure a camera
run use `scripts/qualify_urdf_arm_gui.py` with `--pose-source rgbd`,
`--experimental --mode nav --simulator pybullet`, the F100 robot,
`--map mobile_fetch_lab_f100_walled --pick-place fetch_block drop_table`,
`--task-timeout 840` and a fresh SSD output folder. Inspect the fitted
pose, both pad forces at close, measured rise, loaded action and withdrawal.
The independent [observer](tutorials/myagv-pro.md#compare-the-open-and-walled-rooms)
can run on the same isolated ROS domain before launch.

December 20 F100 follow-up. [Harmonic and Isaac](status/evidence/r143-pro630-f100-2026-11-20/README.md#december-20-deliveries)
completed the GUI delivery on `mobile_fetch_lab_f100`. Keep the 1000 Hz
Harmonic step, low transverse roller friction, measured flange alignment
and limited yaw correction with an extended arm. After rebuilding the
adapter check that RViz receives file URIs. For PyBullet Navigation,
source the workspace and confirm `FollowPath.max_speed_xy` is 0.075
and `FollowPath.max_vel_theta` is 0.15 on `/controller_server`.
The [measured PyBullet delivery](status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery)
needed a 0.014 m/s docking floor after loaded scaling. Keep the
5 mm tolerance. The 141 mm error compares the latest AMCL sample to
truth at handoff. Compare `localization_at_sample.error_m` against
`travel_to_stop_m` in the next receipt before tuning the particle filter. Check both
dedicated pads through transit and block stability during withdrawal.

December 19 cylinder follow-up. For [TIAGo can deliveries](status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder)
keep the 180 mm Isaac cylinder approach and intersect the planning
limits with the source articulation. Attempt 5 explains why a rounded
MJCF limit can invalidate a whole command. Rebuild `robot_lab_utils` and
`robot_lab_gui` together for the shared fetch result checks. A loaded
Nav2 claim needs both costmaps, a terminal action and a measured dock.
Check the withdrawal separately. The GUI qualifier and the CLI with
`--transit nav2` enforce both checks.

December 19 follow-up. For the [TIAGo block task](status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries),
use the corrected head-camera runs as the reference. The GUI qualifier
now requires a measured object pose and peak drift through withdrawal.
On Navigation runs inspect both costmap acknowledgements and the Nav2
result. A canceled goal with `handed_over: true` records the transition
to direct docking. It does not show Nav2 driving to the table itself.

December 18 camera work. Reproduce the [Panda mesh trials](status/evidence/r57-workcell-rgbd-2026-12-18/README.md)
with the URDF profile. Check `pose_source`, `perceived`, lift and retreat
in the task report. If estimation fails, [replay the rejected sample](tutorials/urdf-arm-pick-place.md#diagnose-a-camera-rejection).
Keep appearance changes specific to the renderer. The camera fits an
upper outline and cannot see the arch cutout beneath it.

December 18 TIAGo correction. The [December 17 traces](status/evidence/v6-tiago-park-2026-12-17/clearance-audit.json)
show the block falling during chassis withdrawal. Require a fresh
`clear_arrived` object pose and both release drift checks on future
mobile fetches. Keep the 0.010 rad joint gate and the source caster
friction. The interlock probes remain valid independently of the fall.

December 17 manipulation. Preserve the F100 gripper housing hull and
bilateral closure cutoff when repeating the Gazebo Harmonic GUI fetch.
The measured mission used the experimental Display profile, direct drive
and simulator poses on the short-block map. Use the
[reproduction command](status/evidence/r143-pro630-f100-2026-11-20/README.md#normal-gui-fetch-december-17).
The Panda mesh and arch workcells also completed in Gazebo Fortress.
Keep the staged STL collision geometry and free-body pose bridge.

December 3 manipulation: the Harmonic F100 pad candidate gives each source
CAD pad a fixed single-collision link. The mounted ROS qualifier checks
exact named contact loads in both Gazebo and the shared articulation state.
Use the stock Featherstone engine and preserve the original rigid mass,
inertia, collision geometry, shaft effort and followers. Keep the GUI
Fetch gate tied to a measured workcell mission. The URDF mobile fetch
executor also checks the chassis sweep against authored heightfield grades
and edges on direct drive legs. A profile starts with level terrain only
and may declare a measured `max_direct_terrain_slope_deg`. Nav2 still plans
its transit leg; on heightfield maps its paths are checked against the same limit
before the base moves and on every replan. [F100 fixture commands](status/evidence/r143-pro630-f100-2026-11-20/README.md#dedicated-cad-pad-feedback).

November 28 manipulation: preserve the measured loaded PyBullet F100
opt-in profile, including the single shaft effort, both pads, measured
release and final clearance. The Isaac profile uses actual-pose gravity compensation within the same
effort budgets. It completed the normal GUI fetch and final back-away.
Preserve the measured 1.25 mm alignment gate while adding repeats. On
Harmonic, reuse the calibrated single-shaft fixture and the native mounted
position drive. The fixed flange held the 40 g short block. With the complete
robot under gravity, the direct-control screen passed jaw and forward
motion and fell short of the lateral target. The next checks are lateral
traction, contact on the mounted robot and the normal GUI fetch.
[Harmonic reproduction](status/evidence/r143-pro630-f100-2026-11-20/README.md#mounted-harmonic-test).
[PyBullet receipt](status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-full-fetch-2026-11-27.json) · [Isaac receipt](status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-full-fetch-2026-11-28.json).

The original Stretch passed the camera-guided local cylinder pick and
Pickup bench release. Preserve matched scene and source IDs, the stopped
base gate, supported-release checks and the captured motor reference.
The original Stretch completed the loaded MuJoCo GUI delivery in three
replays, including two costmap acknowledgements and supported release.
Preserve the near-side offset, telescope alignment and source lift axis.
Continue other maps, payloads and backends from the measured scope.
The Panda stepped-part placement in MuJoCo also passed. Preserve its
full compound projection and measured upright, settled release.
[Stretch delivery receipt](status/evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run1-2026-11-28.json) · [Stepped part receipt](status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-place-2026-11-28.json).

November 22 F100 loaded pickup: PyBullet's fixed-base replay with added
transmission inertia, 100 solver iterations, four non-contact iterations
and gear ERP 0.35 produced 19/19 bilateral samples below 0.01 rad follower
error. The private GUI candidate uses one 0.8 N m motor. Isaac's previous
run had about 4 mm of sideways tool error after a 0.0091 rad base heading
change. The optional pregrasp check can replan twice from fresh settled
measurements if the second estimate improves. Preserve both force gates, custody and the supported release
claim. [F100 evidence](status/evidence/r143-pro630-f100-2026-11-20/README.md).

November 21 F100 Navigation passed one normal GUI fetch on
`mobile_fetch_lab_f100` with DWB, AMCL, and MuJoCo Navigation shoulder
damping. Preserve the original shoulder effort cap, pad-force and
footprint gates, the terminal Nav2 handoff and the 445 mm docking reach.
The readiness marker checks the recorded controller and installed model.
Continue loaded PyBullet and Isaac gripper missions.
[Navigation receipt](status/evidence/r143-pro630-f100-2026-11-20/nav-gui-fetch-confirmed.json).

November 21 Stretch camera targets: the Mobile manipulation lab family
now has an upright-cylinder variant. The native task GUI can build an
unheld reach from a matching camera observation. Preserve the existing
fiducial and RGB-D box source IDs, the primitive estimate's separate cache,
compiled geometry matching, and the instrumented custody and release gates.
Live Stretch cylinder detection and physical missions remain pending.
[Camera tutorial](tutorials/rgbd-object-targets.md).

November 21 Pro630/F100: normal MuJoCo Display run 11 completed the
short-block GUI fetch through supported release and base clearance.
Preserve the 445 mm place dock, calibrated shaft and follower armature,
single effort budget, fresh bilateral pad checks and measured-jaw contact
depth guard. The first Navigation run lifted the block and reached both
costmap acknowledgements, then stopped on the held-arm interlock. Preserve
the simulator drive gate and the owned-action pause handling in the retry.
Record the Nav2 outcome, release and clearance before promoting the mode.
Keep PyBullet scoped to its own linkage and pad data. Isaac has passive
rotary joint authoring verified at the USD schema level and needs live travel.
[Completed fetch evidence](status/evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-fetch).

November 20 Pro630/F100: preserve the separate same-family mounted variant,
original arm mesh hashes and one shaft effort budget with five passive
followers. The normal MuJoCo GUI Open/Close screen passes for `nav_empty`,
and both variants completed small flange moves. Flange plans hold the
gripper. Use the CAD-derived pad contacts and aperture curve when
implementing loaded custody. The nominal grasp reference is fixed and
pad depth varies with angle. The short-block Mobile fetch lab variant has
a collision-checked private pickup path. Gate the experimental fetch on
normal force on both pads and measured payload rise. The unloaded jaw and
flange GUI screens pass. The isolated fixture established contact but did
not lift the loose block. Keep the scoped End session cleanup when
the ROS context is already closed. [F100 receipt](status/evidence/r143-pro630-f100-2026-11-20/README.md).

November 20 lying cylinders: use the **Arm pick-and-place lab** map family
and the side-lying cylinder variant. Preserve the diameter grasp perpendicular
to the actual cylinder axis, oriented height and complete support projection,
and measured release checks. Panda planner checks cover both orientations.
Run a physical pickup, unsupported lift and supported release before changing
readiness markers. The centred Isaac cylinder uses the original SDF mass,
pose and friction.

November 20 process cleanup: direct tracked and shared-world Fleet launches
now install the detached watcher used by the normal simulation launch.
Keep the unique per-run marker and automatic inheritance when included from
another Robot Lab launch. Keep the private track engine, partition, resource
and plugin paths. Existing pre-change simulator processes are separate from
the new watcher.

November 20 TIAGo on Isaac: optional compliant native prismatic coupling
matches jaw openings while preserving the two original position drives.
Single-finger requests address the pair. Preserve both 16 N caps, measured
skew feedback and Stop generation. The first native run should check jaw
tracking and block motion during closure, then lift and release. The installed
Isaac 6.0.1 schema check is on SSD under `tiago-isaac-symmetric-grip-20261120`.

November 20 fleet floor binding: keep each queued goal's floor, the
independently observed body floor, and the acknowledged Nav2 map in agreement.
The RMF adapter tags graph waypoints and native transport binds approach and
exit routes to their authored floors. Match coverage members by floor and map.
Keep `ign gazebo -s` and `-g` as separate directly parent-bound processes in
shared-world launch. Offline floor and actual subprocess checks pass. A new
live mixed-floor trial remains pending.

November 20 MOLAR cargo: the Fleet GUI option spawns a loose reference
box on the stowed deck. Preserve the measured retention gate and restart
requirement after loss; do not move the deck from under the box with a
scoped reset. Loaded boarding is measured; a loaded ride and return are
still pending. See [cargo evidence](status/evidence/r11-molar-fleet-cargo-2026-11-20/README.md).

November 20 MOLAR return: one Gazebo Open-RMF round trip passes with the
widened L1 landing, forward-only retreat and Spin at the upper approach.
Keep the collision world and occupancy grid generated together, and
preserve the scan, lease and measured settling checks. The
[return receipt](status/evidence/r11-molar-rmf-return-2026-11-20/README.md)
covers a single unladen MOLAR. Claude retains the tracked-vehicle terrain lane.

November 20 fleet continuation: Codex owns MOLAR's Open-RMF lift graph
and cabin turn. Claude retains Shadow Hand and other manipulation work.
Use the [fleet receipt](status/evidence/r11-molar-rmf-2026-11-20/README.md)
for scope and reproduction. Preserve the small-base graph defaults,
car/floor events, physical admission and actual settling checks.

November 20 parallel work: Claude retains Allegro and object/fetch work.
Codex delivered TIAGo's manual tool-pose panel (R5.9): source TCP in the
base frame, held head/fingers, bounded multi-goal IK and explicit joint-route
execution. Preserve lease, scene and measured endpoint checks. The
[normal GUI reach receipt](status/evidence/tiago-cartesian-2026-11-20/README.md)
is scoped to MuJoCo `nav_empty`. Check both `mujoco_spawner` and
`native_asset_display` before starting a simulation alongside another agent.

November 14 TIAGo joint planning: the normal MuJoCo Mobile arm page has
**Plan targets / Plan Home → Execute plan**. Preserve the private MjModel/
MjData clone, compiled scene/snapshot hashes, existing bounded configuration
search, exact reduced per-channel slew, source force ceilings and separate
execution. Ready plans expire after ten seconds. Live geometry/world/mocap/
equality/base/held-joint changes, new/worsening contacts, tracking, deadlines,
faults and lease loss revoke plans. Operator Stop retains its plant-generation
and heartbeat revocation; internal settled planning holds preserve the
authorized lease. Direct commands interrupt an active plan with a whole-route
Stop and require observing/retrying against the new generation. One hundred
final checks and three builds pass; actual normal GUI TIAGo/nav_empty joint
routes complete, and GUI Stop interrupts a second route. Flex scenes and
other-backend planning remain unavailable. Continue Cartesian/TCP IK, object/
custody and payload/map workflows under R5.9, which remains partial.
[Guide](tutorials/tiago.md#plan-joint-targets-in-mujoco) ·
[receipt](status/evidence/tiago-joint-planning-2026-11-14/README.md).

November 14 TIAGo: complete official PMB2/arm/pal-gripper source adapter is
installed with five immutable Apache-2.0 dependencies, original URDF mechanics,
twelve independent position channels and the existing Drive/Mobile arm GUI
page. Preserve source effort limits, low-friction fixed public-simulation
casters, declared lab servo/sensor caps and mutual motion/heartbeat gates.
Source antenna/tool tensors are degenerate; importer regularization, tiny
mass bounds and rest-contact exclusions must remain explicit. MuJoCo/PyBullet/Isaac
GUI-derived Display head/torso/arm/finger/forward/Stop/RGB screens are measured
(0.297/0.449/0.377 m), not
object or mapping/navigation missions. Cameras must use actual moving-head
carriers; fixed-link fusion cannot justify a zero-pose root fallback across
movable joints. Isaac native gravity must skip six root-wrench columns;
reserve original efforts, bind source friction on instance roots and port
wheel torque/viscous units through native axis friction, retaining motor limits.
125 focused checks pass. Source Home is an endpoint,
not a collision-planned trajectory. Continue R5.9 source-specific planning,
custody, payload footprints and map workflows; Fortress port remains open.
[Guide](tutorials/tiago.md) · [receipt](status/evidence/tiago-2026-11-14/README.md).

November 14 unmarked targets: R5.9 now has configured upright color-box RGB-D
poses in the native mobile task builder. Preserve independent method caches,
collision-box-center reference, source/scene/plant/size/age gates, unheld-only
camera reaches and no truth fallback. RGB/depth/calibration must align; retry
one pair briefly for image-time TF instead of using latest TF. The installed
unmarked map variant stays in the existing manipulation-map family; normal
GUI command preview/selection is checked without starting motion. An actual
observer-camera MuJoCo render measures 0.494 mm center error. A later native
Stretch head-only source-motor trial detects the cube in four frames; wait for
base settling, preserve its interlock and the guide's source-specific view
seeds. 52 focused checks plus updated GUI feedback checks and four package
builds pass. General recognition,
full native-camera robot tasks and further sources remain. [Guide](tutorials/rgbd-object-targets.md)
and [receipt](status/evidence/unmarked-rgbd-2026-11-14/README.md).

November 14 manipulation continuation: preserve the RGB/CameraInfo pairing,
image-time TF and source/scene/plant-bound camera-marker task targets;
[camera receipt](status/camera-object-targets-2026-11-14.md). Panda has a normal
GUI explicitly started automatic box task with original actions/planning,
source-finger-aware upper pinches, actual attachment ACK, measured custody and
operator-selected lift/approach height. Keep arm-only planning seeds as state
diffs, avoid duplicate world REMOVE on attachment and restrict hidden Gait
focus callbacks to the selected gait workflow. Actual source/world keyframes
and light-cube support aggregation are repaired. One normal GUI Panda/MuJoCo/
`mobile_manipulation_lab` run completes two cycles and 38 stages with actual
unsupported grasp and supported release; preserve frozen placement poses and
bounded alternate IK seeds. [Receipt](status/evidence/manipulation-2026-11-14/README.md).
Other object/source/backend missions remain separate; failures stay on SSD.
UMI source-axis lift/hold/lower and sustained supported release are implemented;
38 hand checks pass. One pinned UMI source component lifts 49.0 mm, seats
1.52 mm onto support and releases. Preserve corrected positive closure,
distal-pad fixture geometry, passive-load effort projection, bounded mount
gravity support and measured unsupported-payload gravity gate. Normal GUI UMI
and wider R5.7/R5.8/R5.9 source/backend missions remain open. [Panda guide](tutorials/panda-object-tasks.md)
and [Hand guide](tutorials/native-hand-controls.md#source-axis-object-transport).
The current ROADMAP implementation queue remains authoritative.

November 14 car continuation: preserve the normal Drive-panel parking UI,
exact owned-launch/current-instance binding, active-navigator lifecycle gate,
whole-operation deadline (including server/acceptance waits), operator lease,
fresh ROS-clock transforms/costmap and swept authored footprint. Manual Drive,
Stop/Space/close cancel parking; late accepted goals are canceled and another
navigation owner interrupts correction. A corrected heading/depth outside
10 cm must report failed. [Guide](tutorials/car-parking.md) and
[implementation receipt](status/car-parking-gui-2026-11-14.md). The two slalom
failures and wider course/map/backend qualification remain open.
Published takeover CI is green at `31db2d73`, run 43562150247 (all tiers,
25-package build and registry); the following parking batch has separate CI.

November 14 takeover: the user confirms Claude has stopped; **Codex owns the
current checkout and remaining implementation**. Preserve the integrated
algorithm/seed/relay changes in `ac906819`, the native MuJoCo relay branch,
disjoint absolute fault routes, unique SSD trace writers and seed-before-sensor
ordering. Panda now has explicit top/side/retreat plans; Stretch recipes select
world-axis approach distance independently of pad orientation. The control
column reserves room for actual arm widgets. The official Humble converter is
hash-checked in an SSD overlay; source `scripts/ssd_env.sh` after ROS/workspace
setup before the GUI. [Takeover receipt](status/takeover-2026-11-14.md) records
passed checks and retained failures. Current-revision published CI and complete
source-robot manipulation missions remain separate acceptance. Continue R5.9's
perception/source pipelines, then R5.7 sequencing/geometry and the rest of the
ROADMAP implementation queue. Older Claude ownership notes below are history.

November 14 Codex R5.9 IK branches: preserve measured/midpoint/four seeded source IK starts, duplicate/collision filtering, multi-goal directed configuration search and actual motor-slew checks. Keep held coordinates, source bounds, payload relation, original eight-second/64-waypoint limits and valid found paths when optional shortening exhausts its budget. Forty-three focused checks and three builds pass; [receipt](status/ik-branches-2026-11-14.md). Actual loaded source missions remain open; Claude owns algorithm/seed/launch work.

November 14 Codex CI dependency follow-up: `a2b5e281` passed fast/physics, then integration collection lacked pymavlink for the heading-gate fixture. Both workflows now pin the existing runtime version 2.4.50; ten heading/walkway checks pass locally. Full published rerun pending; [receipt](status/evidence/ci-mavlink-2026-11-14/README.md). Claude owns algorithm/seed/launch files; Codex continues R5.9 IK branches.

November 14 Codex R5.9 orientation: preserve optional authored first-pad world orientation, keep-mode fixed wrist controls and sampled 0.05 rad/live 0.08 rad envelope, actual final-angle gate for explicit poses, normalized source-bound task fields and GUI recipe options. Legacy position-only tasks remain valid. [Receipt](status/reach-orientation-2026-11-14.md). Alternate IK branches and full loaded source missions remain open; Claude owns fleet/drone/import work.

November 14 CI follow-up: `d4eb4d5a` run 43530569788 failed only the R6.8 world-copy test importing ROS from the unsourced fast tier. It remains required in the sourced integration tier; local check passes. New GUI builder source path is explicit. Do not hide/skip that test or call the historical ecaaa133 CI certificate current. [Scope](status/reach-orientation-2026-11-14.md).

November 14 Codex R5.7 placement: preserve native fixed-box support catalog, projected footprint-fit checks, source/plant-bound grasp transform published only after real scene ACK, explicit placement plans and separate execution/release. Fixed descendants of dynamic bodies are not support surfaces. [Guide/receipt](status/support-placement-2026-11-14.md). Full physical object mission and unattended sequencing remain open. Claude retains drone/import work.

November 13 Codex R5.9 configuration search: preserve seeded bounded bidirectional detours in native_mobile_reach.py/bounded_control_planner.py, actual per-channel source motor-slew collision sampling, fixed base/head/grip, payload relation and 64-waypoint bound. Fifteen focused checks pass, including an independent dense MuJoCo fixture contact audit. Full-pose/alternate-IK planning and real loaded source missions remain open. [Receipt](status/stretch-search-2026-11-13.md). Claude retains drone/import work.

November 13 Codex R5.7: preserve native Panda measured free-box selection, source/plant binding, geometry poses/full dimensions, candidate opening plus scene padding, explicit IK/OMPL stage plans and separate execution. Contact observation changes only after acknowledged matching object scene; unknown world binding stays unready. Fourteen focused checks, four builds and installed widget smoke pass; no new full physical pick/place certificate. [Receipt](status/arm-objects-2026-11-13.md). Claude retains drone/import work.

November 13 Codex R5.8: preserve bounded native hand force feedback, measured-entry unloading, new/worsening external-contact guards and original source gains/force limits. Robotiq component sample holds ~5.25 N per side for 5 N requested after unloading ~12 N. Forty checks and GUI protocol smoke pass; no broader hand/GUI/lift/hardware certificate. [Receipt](status/hand-force-2026-11-13.md). Claude retains drone/import work.

November 13 Codex continuation: preserve [Stretch local object recipes](tutorials/native-object-tasks.md), source affine tendon/mimic kinematics, private deadline-bound planning worker, contact-only blocked-gripper settling, provisional-versus-confirmed payload gating and actual Nav2 shape receipts. The task bench map is installed separately; ordinary robot assets are unchanged. Forty-two focused checks and both source FK/scene attachment plus GUI builder smoke pass; whole physical pick/transport/place remains pending. Claude owns drone/import work.

November 13 Codex R5.9: preserve native Stretch measured object checkpoints, retained payload envelope and stale/mismatched footprint transport gate. Model-derived object/finger selectors are implemented. 26 focused checks, installed GUI smoke and three builds pass at `1e496a9e`; this is not a loaded Nav2/grasp mission. Do not clear payload bounds merely on task cancel. Claude retains drone/import work. [Scope and receipt](status/mobile-custody-2026-11-13.md).

November 12 newest user priority: **R14.2 myAGV Pro before everything else**. The official source base now has a separate installed Gazebo profile, native holonomic control, declared tire/contact/compliance adapter, measured passive joints/sensors, GUI grouping/classification/defaults and one actual normal-GUI Nav2 arrival (0.125 m / 2.23°). Preserve source corner mapping, original inertias/frames, 8 rad/s combined-command bound, observed passive joints and matching DWB/goal-checker thresholds. Do not reuse Fortress-specific friction XML as another backend adapter. The portable roller variant (MuJoCo/PyBullet/Isaac) and R14.3 myAGV Pro + Pro630 (generic `urdf_arm_controls` GUI page, per-profile `base_motion_limits`) are implemented 2026-11-13; R14.4 contributor chapters (docs/learn 9–12) are written; continue with the other roadmap tasks and keep those chapters current when integration recipes change. [Guide](tutorials/myagv-pro.md) · [receipt](status/evidence/myagv-pro-2026-11-12/README.md).


November 12 latest R14.1: the complete MIT source octopod is separately installed with original 27 position servos/2.45 Nm limits, canonical compiled inertias, source flat gait, GUI classification/opt-in/autofill and actual no-map motion/joint/TF receipts. Do not run it through Unitree torque semantics or retain source global mass rescaling when attaching worlds. Velocity requests scale the uncalibrated gait (0.12 requested produced about 0.25 m/s); keep higher modes unavailable. Source-search decisions and tracked-origin corrections are recorded in the R14 search guide. BlueROV2 remains a local license-restricted candidate, not an adopted redistributable model. Continue R6.7 initial implementation before broad validation. [Receipt](status/evidence/counterparts-2026-11-12/README.md).


November 12 latest R14.1: source RB-SUMMIT-STEEL is installed with original mechanics, contact model and limits, a Fortress friction/ROS2-control port, declared kit, actual Display holonomic control and GUI defaults. Measured forward/reverse/strafe/yaw and sensor data; publisher-loss travel 0.112 m, final speed zero. Preserve native XML prefixes and original friction frame through fixed-joint merging; expired leases reset wheel motion and retain 4WS angles. Higher-mode GUI/footprint implementation is separate from mission qualification. Continue remaining source-search decisions and license review, then R6.7. [Receipt](status/evidence/counterparts-2026-11-12/README.md).

November 12 latest R14.1: BlueROV2 Heavy is now a separate experimental source candidate with exact-frame conversion, native forces/watchdog, declared ENU/RGB-D kit and normal GUI Marine command autofill. One actual run measured 1.1373 m travel and 1.4250 rad yaw; source-license/third-party mesh review and broader missions remain pending. Continue Summit-XL and remaining R14.1 search rows before R6.7. [Receipt](status/evidence/counterparts-2026-11-12/README.md).

November 12 R14.1 continuation: complete VRX WAM-V H is installed separately with a private Fortress ABI port of upstream water equations, source-bounded thrust, normal GUI Marine controls/classification and RGB-D autofill. One clear-water run measured 1.8785 m travel and 0.7413 rad turn; no broad mission/wave/contact qualification. Continue BlueROV2, Summit-XL and remaining source-search rows before R6.7. [Receipt](status/evidence/counterparts-2026-11-12/README.md).

November 12 R14.1: source-native TurtleBot4 cleaning is installed as a separate variant, with four required cliff scans, original bumper bridge and GUI experimental opt-in. One Gazebo zone-clean/dock completed; [receipt](status/evidence/counterparts-2026-11-12/README.md). Continue WAM-V, BlueROV2, Summit-XL and the remaining source search before R6.7. Preserve original profiles/certificates; no broad qualification from this run.

November 12 sequential implementation: CI passes all required gates at `ecaaa133` (run 43155923238).
R13.3 now has an actual Gazebo-render-trained, locally provisioned experimental model and GUI/CLI
autofill, with its training input transform preserved. Initial implementation is complete; runtime
acceptance remains partial. Do not promote the candidate: deployed cable recall is 1/13 and shoe
false positives remain. Read [the model receipt](status/evidence/vacuum-camera-model-2026-11-12/README.md).
Continue R14.1, then the remaining implementation queue in order; broad validation stays later.

November 11 CI review: recent jobs fail in `setup-ros` while the hosted runner upgrades Firefox through an unreachable Snap store, before project build/tests. Both workflows now hold the preinstalled browser package during setup. This changes ephemeral runners only. YAML/shell syntax passes; inspect the exact repaired commit's CI before restoring R1.3 to done. [Receipt](status/evidence/ci-firefox-2026-11-11/README.md). The user confirmed one active owner and requested review of every edit.

November 11 continuation: the user resumed work. Follow the **current implementation queue**, not the historical November 3 fleet stop. Codex owns R13.3 camera integration. Learned detector launch/GUI selection, bounded object snapshots, corrected training split/input, and independent swept-body clearance reporting are implemented. A trained checkpoint and learned-camera physical mission remain pending. Read [the receipt](status/evidence/vacuum-camera-2026-11-11/README.md) and [camera guide](tutorials/vacuum-camera.md). Preserve the pre-existing charger/map edits. Continue R13.3 before R14.1 and later implementation tasks; do not restart the fleet validation campaign ahead of them.

November 11 charger placement: R11.3 is complete; [receipt/guide](status/charger-setback-2026-11-11.md) supersedes only the R11.2 map placements. Cabinets moved 0.35 m outward; goals/robot models unchanged. Map build and three native checks pass; broader mission acceptance remains separate.

November 11 MOLAR photo assets: R11.2 is complete in its bounded scope; read [the native refresh](status/photo-model-refresh-2026-11-11.md). Models/maps are refreshed, two asset packages build and 97 checks pass. Preserve be016bd0 navigation/station-transfer work and unrelated legged-policy changes. Geometry-only provisioning avoids registration regressions. This does not complete broad R11/backend/mission qualification.

**November 10, 2026: [ROADMAP.md](../ROADMAP.md) is the single goal list.** Every remaining task is there in one format, with an implementation queue (work it first, top to bottom), a validation queue (after) and how-to steps per task. The old checklist and roadmap text are archived in [status/archive/](status/archive/). The dated paragraphs below are history; where they conflict with the roadmap, the roadmap wins.

**Historical stop at the user's request — November 3 (resumed November 11).** Code through `5e7d29b1` is committed on `master`. The user requested committing everything and stopping for today; the user has since resumed, with the November 10 implementation queue taking priority. The owned `fleet-concurrent-12` probe was stopped and cleaned up after 319.046 wall seconds, with its actual result and explicit user-stop note preserved. Do not count that interruption as a completed four-stop mission.

On resumption, read the November 3 receipt and start a fresh fleet output directory/domain/partition. Preserve the flat deck, 10 mm panel clearance, force PID limits, 0.1 mm initial opening gate, original 3 mm continuous tracking, monotone open-panel classification and immutable 1800 s facility queue wait (600 s default elsewhere). Fifty focused facility checks pass. Next is the complete two-member parked L0→L1→L0 wave; original/source/backend matrices and other acceptance remain partial. Resume instructions are in the [current delivery](status/curves-terrain-concurrency-2026-11-03.md).

November 3 continuation from `43473387`: read [curves/terrain/concurrency delivery](status/curves-terrain-concurrency-2026-11-03.md), [receipt](status/evidence/curves-terrain-concurrency-2026-11-03/README.md) and [GUI tutorial](tutorials/curves-terrain-concurrency.md). Preserve the pinned Dubins flow/braking envelope, native contact-force serializer, source-coordinate/mass adapters, level terrain reference, real support/slip confidence and floor-aware traffic/parking. Initial adapters are implemented; broader per-model/backend and multi-member parking/floor acceptance stays partial. Retain failed source/SDK/timeout trials, use finite declared budgets and do not refresh historical policy certificates from this delivery.

Final Isaac reconciliation through `1d8b29a8`: the octopod low-relief travel/hold screen now passes on all four backends; Isaac trial 13 measured 0.1926 m progress / 0.0008 m hold drift in 276.177 wall seconds. Preserve the source controller as sole `/gait/state` owner, separate `/gait/plant_state` diagnostics, actual SDK root-body/contact-view initialization and finite collision bounds. Schema/debug flags are not mission proof. The two-member floor producer and unused occupied-recovery helpers in later commits do not have completed physical receipts.

November 2 workflow continuation from `8b958e97`: preserve the bounded facility itinerary queue/reservations, durable SDK session ownership and explicit footprint/interlock recovery. Empty-car mid-shaft recovery and one Bumperbot two-stop queued floor round-trip are measured; occupied recovery/concurrent members remain separate. Preserve marine worker generations, neutral replanning and AUV corner refusal. Aerial formation itineraries now have native Plan/Execute, bounded source/swept-peer planning and FCU-epoch settling; no new flight certificate. [Delivery](status/workflow-continuation-2026-11-02.md), [receipt](status/evidence/workflow-continuation-2026-11-02/README.md). The stale aerial owner is reclaimed by Codex per the user's no-other-agent instruction. Full platform remains partial.

November 2 GUI usability: preserve Home, the shared purpose-based shell, Ctrl+K navigation-only search, responsive sidebar, contextual help and the unified control selector. Control notebook pages and legacy `show_tab` aliases remain; keep secondary pages such as Marine missions reachable. Search must contain movement/launch key presses while allowing key releases. [Guide](tutorials/gui-quickstart.md). This UI delivery does not refresh robot mission certificates.

November 2 GUI learning delivery: preserve the existing Health workspace's **Learn & diagnose** native explorer, tutorial/source reader and opt-in private ROS graph context. [Guide](architecture/interactive-guide.md), [UI/discovery receipt](status/evidence/architecture-explorer-2026-11-02/README.md). The architecture model is designed wiring; snapshots are advertised endpoints. Neither updates robot mission qualification. Source guards and prior controller certificates remain unchanged.

Latest November 2: [automatic native fleet lift transport](status/evidence/automatic-floor-transport-2026-11-02/README.md) completed one Bumperbot L0-L1-L0 with autonomous boarding, map/costmap transitions and settled exits. The GUI Facility request is implemented. A real native SDK L0-L1-L0 mission also passed in 359.063 wall seconds; actual SDK process-loss/resumption held the car and required explicit re-enablement. Broader multi-robot cases remain separate. Full platform acceptance remains partial.

Latest November 2 continuation: [observation-bound fleet energy, separate floor/AMCL frames and native RMF door/dock routes](status/fleet-continuation-2026-11-02.md). Preserve the source/runtime certificates, gap-to-unknown energy model, scoped upstream serializer correction and measured floor ride. Next: wider SDK conflict/loss, marine and terrain workflows; the automatic native and SDK lift round-trips now have their own receipts. Full platform acceptance remains partial.

Latest November 2: [the floor-transition receipt](status/evidence/fleet-floor-map-transition-2026-11-02/README.md) records one actual Bumperbot L0-L1-L0 ride and per-member Nav2 map switching. Preserve the observed-body floor gate, command hold during map load, 2.15 m lift-door target, and 300 N / 0.25 m/s limits. Energy remains unknown. Continue verified motor-power/charging, broader RMF conflict/loss, and additional robot/floor/map/backend missions. The October 30 [amphibious/facility delivery](status/amphibious-facility-2026-10-30.md) retains its separate source and measurement scope; aerial ownership is unchanged.

October 30 current continuation: read [native snake/surface/actuated tracks](status/native-forms-2026-10-30.md) and [actual receipts](status/evidence/native-forms-2026-10-30/README.md). The grouped installed GUI has 151 profiles / 81 robot families and 52 worlds / 40 families. Snake 2D/3D acquisition and acquired-map Nav2, surface acquisition/two-goal arrival, AUV acquisition and four-flipper/flat-Drive cases are measured. Preserve the exact instantaneous wheel Jacobian/current contacts, mean-heading virtual scan/static-TF batch, fixed world/map prior and shape-hold terminal handling. Preserve source/actuated tracked variants, native force PID/target bridges, surface rate/heading control and native watchdog. Initial implementation still includes amphibious and real RMF doors/lifts/docking/energy adapters; terrain, further saved-map/obstacle missions and the older queue remain. Aerial R10.3 retains its recorded owner. Earlier dated remaining lists below are historical.

Latest October 27 continuation: read [native workflows](status/native-workflows-2026-10-27.md) and [actual receipts](status/evidence/native-workflows-2026-10-27/README.md). Automatic native workloads, fleet batch reset, the explicit two-drone range reference and complete tracked family are delivered with named physical cases. Catalog is 148 profiles / 79 selectable families. Preserve native truth clocks, bytewise MAVLink parameters, exact sensor-kit envelope approval, tracked IMU/QoS/low-turn fixes and the private SSD DART prefix. Full platform/extension acceptance remains partial; continue the named additional forms/infrastructure/matrices without rerunning catalog repair or storage relocation.

October 27 workflow delivery: the seven missing registrations are restored.
Read [the current delivery](status/workflows-2026-10-27.md) and
[remaining-work execution guide](REMAINING_WORK_GUIDE.md). Ground Fleet,
Aerial Swarm, real fleet batches, marine save/reload/estimated routes and
multi-leg acquired-map/goal controls are implemented. Scoped actual missions
are recorded; full R10/platform acceptance remains partial. Continue the named
aerial/AUV/terrain/infrastructure gaps and additional forms/workloads before
the older roadmap. Preserve historical certificates, claim current ownership,
work on master and keep artifacts on SSD. Simulation does not require physical
robot access. Earlier dated owner/next-task paragraphs below are historical.

October 20 continuation: read [the current extension checkpoint](status/extension-2026-10-20.md).
Codex owns R10 completion; the completed Go2 export, basic fleet queues and
round 57 results supersede older "ongoing/queued" summaries. Keep imported
profiles, initial implementation and physical qualification distinct.

These are the repository's current operating rules. The dated
[2026-09-07 audit](status/audit-2026-09-07.md) is historical evidence, not the
current source snapshot; use [`platform-status.yaml`](status/platform-status.yaml)
for live task state, [current status](status/CURRENT_STATUS.md) for the
published checkpoint, and the [workflow](WORKFLOW.md) for commands.

## Read first, in this order

1. [`docs/status/platform-status.yaml`](status/platform-status.yaml) — the authoritative
   task ledger: states, owners, dependencies, evidence, `next_task`.
2. [`ROADMAP.md`](../ROADMAP.md) — the single goal list: priority order, how-to steps and acceptance for every task.
3. [`docs/status/audit-2026-10-02.md`](status/audit-2026-10-02.md) and
   [`docs/status/continuation-2026-10-07.md`](status/continuation-2026-10-07.md) —
   audited claim boundaries, latest measured work and retained failures.
4. [`docs/PATCH_EXECUTION_GUIDE.md`](PATCH_EXECUTION_GUIDE.md) and
   [`docs/ASSET_EXTENSION_GUIDE.md`](ASSET_EXTENSION_GUIDE.md) — execution steps,
   upstream pins and acceptance for stabilization and newly requested work.

## Session rules

- **Claim before you change.** Set `owner` on your task in `platform-status.yaml`
  (state `active`) before editing shared files. One coordinator owns the ledgers;
  one owner per task.
- **Work the declared order.** Default sequence R0 → R1 → R2 → R3 → R4 → R5/R6 →
  R7 → R8 → R9. `next_task` in the ledger names the current front of the queue.
  Parallel-ready tasks are listed under `parallel_ready_after_R0`.
- **Implementation first (October 9 user priority).** Build missing reusable
  features and integrations before broad validation. Codex/Claude implement;
  validation is a separate, currently unassigned follow-up lane. Avoid repeated
  full-suite or map/backend campaigns during initial implementation. Source
  limits, Stop and watchdog are functional requirements, not deferred features.
  Record implemented candidates and validation pending separately; preserve
  historical acceptance/source certificates. Read the ledger's
  `implementation_first` queue and
  [implementation checkpoint](status/implementation-2026-10-09.md).
- **Respect scope paths.** Keep changes inside the task's `scope_paths`. If you
  need to touch something else, note it in the task and coordinate with its owner.
- **Evidence or it did not happen.** A task moves to `done` only when its
  acceptance criteria (ROADMAP.md) pass and the evidence paths exist and support
  the claim. Record commands, revision and negative results, not just successes.
- **States:** `queued` → `active` → (`partial` | `blocked`) → `done`.
  `partial` means useful work exists but acceptance has not passed. A `blocked`
  task must name the exact prerequisite, the attempted checks and the unblock action.
- **Do not silently weaken tests.** If evidence fails, reopen the task and record it.
- **Record scope with every claim.** Name the source revision, host/backend,
  command, seed, artifact paths and what was not tested. Do not copy a historical
  audit count into a current qualification claim.

## Commit discipline

- The user requests work directly on the existing `master` branch, with pushes
  to `origin/master` when requested. Do not create extra branches or worktrees
  unless explicitly requested.
- Update `platform-status.yaml` in the same change that completes, blocks or
  re-scopes a task (state, owner, evidence, `next_task`, `updated` date).
- Keep the ledger and ROADMAP consistent; ROADMAP owns scope/acceptance,
  the YAML owns state/ownership.
- One logical change per commit; include the task ID in the message
  (e.g. `R1.1: fix benchmark executable ROS placement`).

## Current continuation

**October 15 native AUV continuation from `815e54e`:** complete pinned Fuel-v3
CC-BY Tethys, native propeller/fins and explicit internal trim are installed in
the normal registry/Marine workflow. Read [the guide](tutorials/tethys-auv.md)
and [scope/receipt](status/auv-2026-10-15.md). Fortress 6.18 applies −Ma ×
acceleration: preserve positive added-mass diagonals in both marine plants,
negative drag, and the unchanged original example/earlier failed runs. Added
mass/Coriolis remain enabled. Reef depth/turn and corrected ROV/tank are actual
diagnostics; independent underwater estimation/SLAM/routes remain open.
Keep AUV flow/fin constraints and coasting Stop distinct from hovering ROV
controls. Continue remaining R10 fleet/marine features before the older queue.

**October 15 multi-leg continuation from `8ede6f2`:** source hexapod plus
authored octopod and six-segment/twelve-leg centipede now have MuJoCo Gait,
native Gait/Drive controls/defaults and source-stance previews. Read
[the guide](tutorials/multi-leg-gaits.md), [scope/receipt](status/gaits-2026-10-15.md)
and each model's provenance. Preserve massive trunk roots, original CAD axes/
inertia, in-step force bounds, real contact vs planned support fields, actual
surface spawn rays and timestamp/reset/ownership barriers. Short forward/Stop
diagnostics do not qualify terrain, independent odometry/SLAM/navigation or
other backends. Continue remaining R10 AUV/marine and fleet/swarm integration
before R3–R9; hand off broad qualification separately.

**October 15 marine continuation from `aa72d24`:** one complete first-party
ROV, five water/collision worlds and the native Marine control column now run
with actual Fortress buoyancy/hydrodynamics/thrusters. Read
[the guide](tutorials/marine-rov.md) and [scope/receipt](status/marine-2026-10-15.md).
Preserve source force allocation, `auto` spawn inheritance handling, neutral
ownership, zero-thrust Stop and explicit truth-observer/ideal-pressure labels.
Tank surge/depth/Stop is measured; other worlds, independent sensors/navigation
and AUV remain open. Continue R10 six/eight/many-legged initial integration and
remaining marine/fleet features before the old roadmap; broad validation stays
separate.

**October 15 R10 implementation:** the native Fleet & Swarm shared-world
Gazebo base workflow is implemented experimentally. Read
[the guide](tutorials/fleet-and-swarm.md) and
[actual scope/receipt](status/fleet-2026-10-15.md). Two named bases move
independently; actual Nav2 dispatch, formation motion, heartbeat Stop and an
isolated reset are measured in nav_empty. The Nav2 result still had yaw motion:
settled arrival/contact/broader missions remain open. Preserve the per-instance
controller files, relative parameter-node name, common map remap, TF and
generation barriers, scoped pose-derived reset and Labbot fleet-only 5 cm lidar
clearance. Marine/gait implementation and remaining queue/RMF/coverage/multi-FCU
work come before the old roadmap; do not rerun broad validation now.

**October 14 latest priority:** implement R10 extensions first, then resume
the existing R3–R9 work. R10 adds fleets/swarm, underwater robots and maps,
hexapod/octopod and segmented/centipede forms. Codex owns R10.1/2/3/8 shared-world
Gazebo base/GUI work. [The guide](NEXT_EXTENSION_GUIDE.md) defines
primary source candidates, namespaces/shared-world and marine/gait contracts.
Shared-world, first ROV and first multi-leg gait implementation are partial;
their remaining missions/adapters stay open.
Research and isolated queue jobs do not qualify fleet/swarm or underwater
support. Provision on SSD and group complete models. Preserve existing source
certificates and feature implementations; unfinished old parent acceptance
does not block reuse of the existing working base/controller contracts.

**October 14 Codex hand lane:** `R5.8.native_hands` adds source-authored
DEX-EE PID and Robotiq/UMI coupled-tendon controls, normal GUI poses/autofill,
measured effort/contact guards and owned PID Stop memory. Read
[the guide](tutorials/native-hand-controls.md) and
[scope/receipt](status/native-hands-2026-10-14.md). Preserve the original Panda
gripper. Retain the Robotiq equality-anchor rounding failure; only frame
rounding is tolerated, not altered joint/tendon coefficients. The normal GUI
movement diagnostics and software fixture contact test do not qualify a
stable object grasp or another backend. Continue source hand/object adapters;
broader validation stays separate.

**October 14 Codex aerial lane:** `R5.10.mapped_obstacles` implements
RTAB-Map/depth occupancy ingestion and capture-time map transforms, observed/
static 3D planning, async pre-execution recheck, current lookahead Hold and
operator-command generation guards. [Guide](tutorials/mapped-drone-planning.md),
[scope/receipt](status/aerial-obstacles-2026-10-14.md). The 23 SDK tests and
synthetic ROS/TF diagnostic launch no FCU/plant. Do not refresh old flight
certificates from these checks. Follow the guide's actual insertion/sensor-loss
flight handoff; unknown world geometry, future prediction and other backends
remain separate.

**October 14 Codex independent lane:** `R5.7.native_planning` implements
source-derived full arm planning and actual bounded native action execution
on 13 candidate profiles. [Guide](tutorials/native-arm-planning.md) and
[status/receipt](status/native-arm-planning-2026-10-14.md) record two normal GUI
UR5e/SO101 reach diagnostics, source/FK checks and retained failures. Preserve
Panda's separate actuator/10 mm padding contract; generic arms use explicit
1 mm padding and labeled authored frames. Stop/loss/reset, other eleven arms,
objects and backends remain pending. No old source certificate was broadened.

**October 13 codex independent lane:** `R7.8.bicycle` adds a separate car-only
FollowPath server, source-profile geometry/footprints, forward DUBIN selection,
three GUI controllers and a [bicycle guide](tutorials/bicycle-control.md).
See [the status continuation](status/continuation-2026-10-13-codex.md). Preserve
Claude's running legged/MPPI queues and existing differential-control source;
physical bicycle missions and broader roadmap acceptance remain open.

**Latest October 9 continuation from `bf4b9ba`:** persistent Drone/Drive
click highlights survive pointer leave/release; native Stretch navigation and
taught arm/hand task editing/execution; native-X500 selected-world takeoff
corridor/ceiling checks; actual Nav2 multi-goal queue workloads and explicit
measured results. Read [the continuation](status/implementation-continuation-2026-10-09.md)
and its receipt before changing these paths. Takeoff now requires **Check
takeoff clearance** first; later validation clients must request/check it,
without weakening the existing flight/body/contact acceptance. Broad physical
validation remains deferred. The initial implementation remainder below is
superseded for coordinated tasks/takeoff/point-goal result contracts only.

**October 9 current implementation:** three Unitree exact-model variants,
28 fixed native articulation candidates, Cartesian Servo/teach-replay, measured
Panda attachment scenes, two native Stretch base/sensor/higher-task candidates,
static aerial planning, coplanar collision reduction and actual concurrent
experiments. Nine affected packages built. See
[the implementation checkpoint](status/implementation-2026-10-09.md) for source
files, installation, remaining initial features and deferred qualification.
These candidates do not inherit October 8 physical certificates. Read the
native and concurrent tutorials before adding another controller or runner.

October 8 steering requests all complete robot variants **motion first, then
SLAM, then navigation across compatible maps**. ROADMAP.md and the ledger's
`readiness_order` own this staged acceptance. The active codex lane has repaired
terrain slice connectivity and derived hospital fixture/Collada frames. Husky's
four physical Drive/sensor screens and twenty higher-mode trials now pass,
with normal GUI defaults/autofill and production navigation. Read
[the October 8 checkpoint](status/continuation-2026-10-08.md) and
[robot readiness guide](AI_ROBOT_READINESS_GUIDE.md). Preserve the independent
untracked `scripts/review_occupancy_maps.py`. Exact publication checks are in
the current checkpoint. Controllers are qualified within their named screens; retain failed
hospital/Gazebo and Husky torque-envelope trials. Shared controller changes
must not refresh measured source guards without later physical evidence.

Published **`f74b53f`** map/camera runtime source passes required and scheduled CI;
prior **`ca65f35`** occupancy-v4 passes separately;
preceding **`4fe611a`** passes after the MuJoCo 3.15 flex-contact XML repair. Predecessor **`73fcc47`** passes after the
shared-utilities import repair. The occupancy-v4 lane fixes discarded open mesh wall chains. All 17 installed
extension grids have actual new exports with unchanged worlds/spawns and GUI
paths. Both bases pass eight short single-floor hospital routes across all four
engines; other worlds/two-floor missions remain open. MuJoCo speed remains P4
(one matched Labbot window: 0.1305× real time). Do not reuse v3 grids as complete occupancy. Preserve the separate independent
review script; its mesh checks also need open-chain review by its owner. Earlier **`091d388`** passes build/fast/physics/
integration/registry CI. Final GUI and normal physical Drive/Panda acceptance
have separate actual artifacts. The user additionally requests all maintained
documentation to match this state: README, roadmap, status, tutorials, workflow,
architecture, tests, package guides and agent entry points. Keep dated reports
historical, correct broken commands/links, and retain full-release blockers.

The latest October 7 GUI priority is implemented as a **control column**, not
a row. Read [the workspace guide](tutorials/gui-workspace.md): Drive/Arm/Hand/
Drone pages belong to Launch's `control_notebook`; the main workspace notebook
is reached through the sidebar. Preserve `show_tab` aliases for saved workflows
and real producers. Structural labels in `robot_taxonomy.yaml` never grant
mode/controller support. Shared GUI changes require actual neutral/Drive and
normal native Panda acceptance before refreshing strict source certificates.

The latest October 5 user instruction prioritizes the new extensions before
the older roadmap: R3.6/R6.5–R6.7, R5.10, then R5.7–R5.9. Preserve existing
stabilization fixes; return to R5.6 and the remaining original acceptance next.
Check live task ownership: another agent owns the R6.7 shared heightfield lane.
Use the [roadmap](../ROADMAP.md) and current ledger when coordinating.

Read the [2026-10-02 completion audit](status/audit-2026-10-02.md) first.
It reconciles baseline `2a0aae2`, retains actual measured robot work, and
withdraws unsupported R6/R7/R8/R9 completion from demo/metadata reports.
Do not promote those generators' PASS strings to mission qualification.

All large build, trial, bag and log artifacts on this Jetson must live under
`/workspace` on the SSD. Read [STORAGE.md](STORAGE.md) and source
`scripts/ssd_env.sh`. The 65 dormant PX4 `/tmp` artifacts now resolve through
compatibility symlinks to `/workspace/molar/robot_lab_runtime/px4/legacy-tmp/`.
Their hashes and metadata are retained; do not duplicate them back to eMMC.
Use PX4's `-d` option for a directly launched unattended FCU to avoid pxh
prompt spam. Explicit `/tmp/name` redirections ignore TMPDIR and must be
changed to a persistent SSD run directory.

The user's 2026-09-30 instruction prioritizes the stabilization patches in
[`PATCH_EXECUTION_GUIDE.md`](PATCH_EXECUTION_GUIDE.md) before further expansion.
`priority_patches` in the status ledger records their current state. Follow
that queue when continuing the current session. BHL/Go2's MuJoCo startup
regression is repaired and recorded under
`status/evidence/r52-r53-mujoco-regression-2026-09-30/`: preserve map/robot
spawn defaults and keep catch-up disabled for effort-controlled robots.
The full walking/turning/terrain milestones remain partial. The user now explicitly includes drone work. R5.4
SITL Flight acceptance is measured and its GUI path is available; see
[tutorial](tutorials/px4_x500.md) and [current continuation](status/continuation-2026-10-07.md).
Continue R5.6 four-wheel navigation and the remaining qualification matrix;
do not use the historical no-thrust diagnosis to restart PX4 plant changes.
October 5 adds strict body-pose and obstacle screens, selected real mapping,
reset and publisher-loss work. Each source stage is named; these do not close
the full pattern/backend/map/mode matrix. Use `steering_mode:=crab`, not the
undeclared `four_wheel_steer_mode` argument. The new probes query the running
drive configuration before attributing a steering trial. One mistaken launch
is retained separately from actual crab evidence. Preserve negative RPP,
pre-fix Isaac and mapping/reset trials.

PX4 GUI altitude controls and native `nav_obstacle` flight are measured. All
installed worlds can be selected, but remaining spawn/ceiling/flight cells
remain R5.10. The Worlds tab generates actual occupancy previews; its connected
free region is not a whole-building map. Downloaded extensions use the normal Launch selectors; Installed Extensions shows import status and opens Launch. Provision assets with scripts/provision_extension_assets.py on the SSD; do not add operator download buttons.
R3.6/R6.6 now have 113 installed robot profiles and 17 worlds with exact
import/autofill and named live Panda display/state evidence. Read
[the installation checkpoint](status/evidence/extensions-integrated-2026-10-05/README.md).
Stable pose/texture/backend review, additional fixtures, controllers and robot
missions remain. Official TurtleBot 4 Standard/Lite now have forty named
localization/reset/resume, actual 2D/3D Save Map and clear/obstacle Nav2 screens,
plus eight final source-frame lidar/RGB-D/Drive screens across all four engines.
Normal Launch enables their five modes with compatible defaults/autofill;
see [mode evidence](status/evidence/turtlebot4-modes-2026-10-06/README.md)
and [sensor evidence](status/evidence/turtlebot4-sensors-2026-10-06/README.md).
Preserve Gazebo's selected-world 2 ms cap, Isaac pose-derived ideal twist and
sensor cadence, bounded console/lifecycle queues and normal export cleanup.
Other maps, longer routes, materials and vendor firmware remain unqualified.
Official TurtleBot3 Burger/Waffle/Waffle Pi now have twelve final normal GUI
source LDS/physical Drive/joint/TF/Stop/watchdog screens across all four engines;
forty-eight separate localization/reset/resume, actual 2D Save Map and clear/obstacle
Nav2 screens now pass. Normal GUI enables the four measured modes on every
engine with compatible defaults/autofill. Keep 3D SLAM unavailable for RGB-only cameras.
Read the [TurtleBot3 guide](tutorials/turtlebot3.md) and
[Drive evidence](status/evidence/turtlebot3-sensors-2026-10-07/README.md).
Preserve the original 3.5 m LDS, named nav_empty spawn, virtual-frame inertia
regularizer and profile-local small-wheel servo/watchdog settings. Source
RGB-only cameras do not qualify 3D SLAM. Preserve failed replacement imports
and negative physics trials; do not purge previous working profiles.
Native Panda joint/Hand controls and physical cube lift/release remain. Its
actual MoveIt KDL/OMPL/FCL GUI Plan/Execute now passes two physical TCP targets,
collision/unreachable rejection, joint/finger invalidation, interruptions,
reset, Live Monitor and clean planner shutdown in static `nav_empty`; see
[October 7 control-column regression](status/evidence/panda-cartesian-controls-column-2026-10-07/README.md).
Servo, dynamic/attached-object scenes, repeated pick/place and other backends
remain R5.7–R5.9. Preserve failed trials and the original actuator contracts.
R6.7 terrain and R5.8/R5.9 hand/mobile manipulation need their own
implementation and actual mission proof. The Health tab loads
the ledger and latest report; update those when advancing any task.

The GUI now uses reviewed `asset_groups.yaml` parent families with exact
source-variant IDs and nested components. Do not overwrite runtime/controller
identity with a family alias or guess component mounts. The native Registry
Tk/OpenGL viewport owns its GLX context and bounded background geometry loader;
close it before destroying the Tk window. Read
[the operator guide](tutorials/registry-3d.md) and
[actual render/live-plant evidence](status/evidence/registry-3d-2026-10-07/README.md).
Source SDF visuals are an optional inspection path; physics still prefers
collision geometry. Hospital has six extreme source-pose fixtures; camera Fit
is not a world/collision/navigation repair. Keep buffers and full meshes on SSD.

The support generator now indexes exact hashed screens and derives blocked
release gates from unfinished tasks. Do not run legacy demonstration scripts
as evidence or overwrite the corrected ledger with their completion flags.

## Historical Go2 continuation and negative evidence

At baseline revision `0be23d2` (2026-09-25), `R5.2` was the next task.
Continue from the Go2 evidence under
`docs/status/evidence/r52-go2-policy-2026-09-25/`: the feed-forward and
opt-in inverse reverse sweeps are recorded. The inverse map reduces low-speed
overdrive but leaves -0.15 m/s in a deadband. Two five-case inverse flat-ground
suites passed all bounded screening checks (four runs total, including two
later repeats). The named `terrain_stairs` task then
failed at the first ledge with 0.115 m drive displacement and 0.527 rad peak tilt;
the process recovered and cleaned up, so this is a failed task rather than a
launch crash.

Bounded perturbation recovery is now measured. With the opt-in diagnostic force
pulse, 5 N and 20 N produce no response above stance noise and are retained as
negative controls; 35 N produces a measurable 0.070 rad peak tilt and settles
upright with no SAFE_STOP; 60 N exceeds the envelope, collapses to 0.139 m and
correctly latches `safe_stop`. The original 60 N re-stand run was inconclusive:
the brief >0.70 rad interval tripped SAFE_STOP but never latched `fallen`, so
the attempt never began. The corrected detector latches after 25 consecutive
warning-or-higher samples following a fall-threshold trip. A clean repeat in
domain 228 records `/go2/fallen` at 3.796 s and `/go2/recovery_state`
`idle → attempting → failed` at 3.796/10.628 s; it finishes upside down at
0.057 m. Recovery success now also requires measured standing height. The
nominal-pose attempt is a valid negative. A pinned MIT-licensed NJU-RLC
recovery actor was then exported to ONNX and wired behind
`go2_recovery_policy_path:=auto` plus `enable_fall_recovery:=true`. Its valid
bounded 60 N trials started at 3.800/3.808 s, timed out at 10.696/10.840 s
and both ended inverted at 0.057 m; the first raw-action trial produced a non-finite action and
failed closed. Fall recovery itself is now a bounded sequenced ladder
(`tuck -> roll -> crouch -> stand`) in `go2_locomotion.py`: each phase has a
predeclared waypoint and a time bound, the roll count is bounded, the nominal
stance pose is commanded only once *measured* tilt is under the 0.8 rad gate,
a trunk past 2.4 rad ends the attempt as `unrecoverable`, and an unmeasured
attitude holds the phase instead of guessing one. `/go2/recovery_state`
publishes the phase with the status (`attempting:tuck`, `attempting:roll`, ...).
Its 60 N trial (domain 230) recorded
`idle -> attempting:tuck -> attempting:roll -> unrecoverable:roll` at
3.864/4.176/4.800 s and stopped driving 5.8 s earlier than the single-phase
attempt; the debounced fall latch fires 0.66 s after the pulse at 1.042 rad and
~3.6 rad/s, so the inversion is still not prevented. A matched 45 N control
never topples and leaves the ladder idle. A 21-trial sweep since then
(`analyze_ladder_sweep.py` -> `ladder_sweep.json`; lateral impulses 45-60 N,
sustained lateral 40-50 N over 1.2-1.5 s, forward 45-70 N, drops from 0.9/1.4 m)
shows the window the ladder can act in is **empty on these maps**: every
toppling trial latches `fallen` at 0.51-1.16 rad already rolling 2.6-7.2 rad/s
and ends inverted at 3.1416 rad / 0.057 m, and everything gentler stays
upright. The trigger, not the sequence, limits a fall trial -- *later measured
to be the wrong attribution: where the fall is catchable the latch is already
on time, and the limit is the 0.42 s catchable collapse against a ~2.3 s
get-up, not the trigger (see the trigger-latency result below)*. To measure the
sequence anyway, `mujoco_spawner.py` now takes `spawn_pitch`/`spawn_roll`
(composing Rz(yaw)*Ry(pitch)*Rx(roll), 0.0 by default, plumbed through both
launches and recorded in the manifest) so a settled fallen pose can be
*placed*; `run_perturbation_trial.sh` gained `PERTURBATION_AXIS`, `SPAWN_Z`,
`SPAWN_PITCH` and `SPAWN_ROLL` for it. From a placed 1.4 rad nose-down pose the
ladder runs `tuck -> roll -> crouch -> stand`, reported `succeeded:stand` at
4.948 s with 0.33 m and 27-36 N on all four feet, and then **fell**, because a
succeeded attempt returned zero effort and the node keeps calling
`FallRecovery.update()` while `fallen` is latched: zero effort *was* the
command. That is fixed - a succeeded attempt now holds the nominal stance
while the same measured evidence that granted the success persists, and stops
the instant it is gone (3 tests; `failed`/`unrecoverable` never hold). The
repeat is bit-identical to the success and holds 0.329 m at 0.01 rad with
28-35 N per foot for the rest of the 20 s trial. A placed 1.4 rad flank pose
is a measured negative in both runs: the sagittal-only brace (hips at zero)
does not right a trunk lying on a stable flank, so the roll phase needs a
qualified lateral hip input. The `stand` phase used to *step* its target from
the crouch waypoint to the nominal stance, which catapulted the robot (0.56 m
airborne, tilt to 0.81 rad) and cost three retries; it now slews the target in
over `FALL_RECOVER_STAND_S` (0.6 s) and the same placed trial succeeds at
2.324 s with no retry and a monotone 0.222 -> 0.331 m rise, holding 0.329 m
afterwards. Read that trial's flags carefully: the probe's whole-run `passed`
is `false` *by construction* (a trial that starts fallen cannot meet
`min_height > 0.15 m` / `max_tilt < 0.35 rad`) and `recovery_screening_pass`
only covers 3.2-5.2 s, so the trace is the evidence. Eight placed-pose trials
(`fall_ladder_envelope_20260928T*`, domains 226-230) then measured the **capture
envelope**: pitch 0.9/1.2/1.6 rad all recover (1.464/2.356/2.296 s) and end at
0.01 rad / 0.329 m, pitch 1.8 rad inverts inside the retraction, 0.6 rad never
trips the fall threshold, and roll 0.9/1.2/1.4 rad all end `failed:roll` at
0.52 rad / 0.139 m. So pitch-dominated collapses are recoverable from ~0.8 to
~1.6 rad, and the roll axis is not recoverable at all above the gate: a
pre-fall retraction has to engage below ~1.6 rad of *pitch*, which is not the
axis any perturbation here produces, and a lateral hip input for the brace has
to come first. That input is now measured: `roll_phase_pose(..., hip_rad=)`
threads an opt-in, per-side-mirrored hip target for the braced pair through
`fall_recovery_roll_brace_hip_rad:=` (default 0.0) and the runner's
`ROLL_BRACE_HIP`. Four placed 1.4 rad flank trials
(`fall_ladder_hip_20260928T{p,n}{04,08}`, domains 226-229) show the sign is
**positive/outward** (negative drives the trunk onto its back: 3.14 rad /
0.057 m), that +0.4 only slows the tilt, and that **+0.8 rad brings the trunk
to 0.66 rad, under the 0.8 rad gate, so the ladder leaves the roll phase for the
first time and reaches `crouch`** — where it then fails, because the crouch
drives the hips back to zero. Next: carry the measured hip input through the
crouch phase and re-measure; the default stays the qualified sagittal-only
brace until then.

Done next: `crouch_phase_pose()` keeps the splay on the same measured pair
while roll dominates (a pitch-dominated pose keeps the plain crouch waypoint,
which is the path that works). Three trials
(`fall_ladder_hipcrouch_20260928T{p08r14,p08r12,p10r14}`, domains 226-228) now
walk the **whole** ladder on the roll axis -- `tuck -> roll -> crouch -> stand` --
with the trunk measured under the gate at the stand entry (min tilt 0.68, 0.68,
0.51 rad), where before it never left `roll`. All three then tip onto their back
within 0.4 s of the stand entry, because `stand` puts the hips back to zero
while the trunk still carries 0.5-0.7 rad of roll. The next increment is a
*graded* release of the measured splay through `stand`; the sign is settled and
is not to be re-guessed.

Done next: `_stand_target()` releases the splay with the trunk's *remaining*
roll -- full at or beyond the 0.35 rad success tilt, tapering to the nominal
stance as the trunk comes upright, only while roll dominates. The same three
trials again (`fall_ladder_hipstand_20260928T*`) now all end **not** inverted at
0.70-0.76 rad / 0.139 m, holding a splayed crouch in the `stand` phase until the
bounded attempt window expires at ~6.8 s (`failed:stand`), where every one of
them used to end at 3.1416 rad / 0.057 m. That is a safety win on an axis that
had none, and it is *not* a stand-up: the robot settles balanced on the splay
(8 N left feet, 2.5 N right), a fixed point -- the splay rolls the trunk up and
also stops the legs gathering under the hips, so the trunk never reaches the tilt
at which the splay would taper. Next candidate: a gather step between `roll` and
`crouch`, or a release keyed on measured load rather than roll angle. Still open:
trigger latency, and the roll-axis get-up.

Two more increments after that, both kept, both measured:

* `roll_phase_pose()` gained a second opt-in input `free_hip_rad`
  (`fall_recovery_roll_free_hip_rad:=`, runner `ROLL_FREE_HIP`): splay the
  *other* pair, leave the braced pair straight ("plant the upper legs for the
  moment, push with the lower ones"). Measured on the placed 1.4 rad flank
  (`fall_ladder_freehip_20260928T*`): same sign requirement (negative still
  inverts), and it does **not** hold the trunk under the gate while driving --
  the trunk dips to 0.50 rad only *after* the attempt stops at 0.96 s, which is
  the reading that makes it look like a success. Not the better primitive.
* The blind roll-cycle count is gone. A cycle is now repeated only while the
  measured tilt keeps improving by `FALL_RECOVER_ROLL_PROGRESS_RAD` (0.15 rad),
  with `FALL_RECOVER_MAX_ROLL_CYCLES` (4) as the absolute cap and the attempt
  window as the outer bound, so a flailing attempt ends on evidence
  ("roll cycle bought less than 0.15 rad of tilt") rather than arithmetic. A
  trunk that merely climbs back out of the gate after a successful roll still
  re-tucks on the count -- that regression was caught by an existing test while
  this was being built, and is now pinned by
  `test_a_roll_cycle_is_repeated_only_while_the_trunk_keeps_improving`.

So the roll axis is where it stops: two primitives measured (braced-pair splay,
free-pair splay), two schedule ideas measured and refuted (release the splay in
the crouch, spend more roll cycles), and the surviving pose is stable, bounded
and *not* standing. On this plant an open-loop waypoint ladder does not stand
the robot up from a flank-lying trunk; it rolls the trunk most of the way to
upright (1.4 -> 0.5-0.7 rad) and stops without inverting it. Closing that gap
needs a closed-loop primitive (a waypoint keyed on more than trunk attitude, or
an actor retrained on this plant) -- a different class of work.

What that primitive must achieve is now measured rather than guessed, from the
recorded foot forces. The obvious first instance -- a contact-keyed release, "let
go of the splay once the measured load shows the legs carry the trunk" -- is a
**provable no-op** on the case it targets: median measured foot load after 3 s
is 126.5 N on a standing robot (and the two independent pitch runs agree to
0.1 N, a useful determinism check) but only **23.8-23.9 N on the flank fixed
point**, 19% of it, with the free pair at 8.1 N and the braced pair at 15.8 N.
The legs are not holding the trunk there, the ground is. So the missing piece is
not a smarter *release*, it is **support creation**: 19% -> ~100% of the weight
while the trunk is still rolled over, which needs the trunk coming up and the
feet gathering at the same time. Whoever builds it should also note the
transient loads peak at 997 N in these trials, so a contact-keyed rule needs a
dwell or it fires on a slam.

Trigger latency is now measured too, and it is **not** the missing piece.
Forward sustained pushes (fall_ladder_pitch_20260928T*, domains 226-229) were
the only untested way to make the robot fall *forward*: 40 N x 2.0 s and 50 N x
1.5 s never topple (peak tilt 0.16 / 0.09 rad), 70 N x 1.0 s inverts by 3.9 s,
and 60 N x 1.5 s is the informative one -- the trunk ramps 0.07 -> 1.50 rad of
*pitch* over 0.42 s (inside the 0.8-1.6 rad capture window) and `fallen` latches
0.10 s after the 0.70 threshold, at 1.1 rad, i.e. **on time**. 0.1 s later it is
at 3.11 rad, because the 60 N force is still applied until 4.5 s. So: where the
latch is late (lateral impulses) the fall is ballistic, and where the fall is
slow enough to catch (forward) the latch is already on time. 0.42 s of catchable
collapse against a ~2.3 s get-up is an order of magnitude no trigger closes.
Both open items are now closed as *measurements*: the trigger is not the lever,
and the roll axis needs a closed-loop primitive rather than another schedule.

One more axis closed while I was in there: the recovery's *authority*. Every
trial until now ran the launch default gain/damping 0.5/0.5, never swept.
`fall_ladder_gain_20260928T*` (domains 226-228, gain/damping 1.0/1.0) shows
doubling it **destroys the one working get-up** -- the placed pitch ladder goes
from `succeeded:stand` at 2.324 s holding 0.329 m to `unrecoverable:roll` at
3.14 rad / 0.057 m -- and rescues neither flank configuration. So 0.5/0.5 is a
measured operating point next to a cliff, and the two catapults this work had to
slew away (the 0.56 m airborne stand entry, and the flip the graded release
prevented) are the same over-drive failure mode. I then wrote that the axis goes
*lower* if it goes anywhere, and tested that too
(`fall_ladder_lowgain_20260928T*`, domains 226-229, 0.3/0.3 and 0.2/0.2): the
prediction is **refuted** — all four placed poses end identically at 0.52 rad /
0.139 m with `failed:roll`, because at that authority the drive cannot alter any
pose. So 0.5/0.5 is a narrow window bounded on both sides, 1.0 over-drives and
inverts, 0.3/0.2 under-drive into a no-op. One thing worth keeping from the low
end: there the ladder **cannot invert anything** (all four ended `failed`, none
`unrecoverable`), so its failure mode is "leave the robot where it fell and say
so", which is the right way to fail.

The one positive result has also been *qualified* rather than trusted: the
placed 1.4 rad nose-down get-up was repeated three times on separate domains
(`fall_ladder_repeat_20260928Tr1..r3`, domains 226-228) and reproduces **4 of 4**
-- `succeeded:stand` at 2.324 / 2.404 / 2.236 / 2.408 s, every one ending at
0.01 rad and 0.329 m. That matters because this work has already seen trials
diverge run-to-run (the control loop is wall-clocked and interleaves with sim
time differently under load), and because a single lucky run is not a claim. It
is the only claim here with repeat evidence; the negatives are consistent across
13 perturbation trials and three placed-pose families. The *envelope* has been
qualified the same way: pitch 0.9 / 1.2 / 1.4 / 1.6 rad now recover **13 of 13**
runs (`fall_ladder_envrep_20260928T*`, domains 226-230) — 3/3/4/3, every one
ending at 0.01 rad and 0.329 m, with the success time saturating at ~2.3 s above
1.2 rad — so the reachable window for a pitch collapse is 0.9-1.6 rad and
reproducible, with the upper edge between 1.6 and 1.8 rad. Fall recovery stays
off by default. Combined poses were run after that, because every placed pose so
far had been single-axis and the roll-vs-pitch dispatch was therefore tested
only on pure single-axis bodies (`fall_ladder_combo_*` and
`fall_ladder_neardiag_*`, domains 226-229). Recovered: pitch 1.0 + roll 0.7
(2.228 s), 1.2 + 0.6, 1.2 + 1.0 and 1.4 + 0.8 (2.216-2.412 s), all ending at
0.01 rad / 0.329 m. Failed: 0.9 + 0.8, 0.9 + 0.9 and 1.0 + 0.9, all on their
backs at 0.057 m. Two corrections came out of it, both to claims of mine:
"nothing on the roll axis" was too strong (a roll-dominant pose with a real
pitch component recovers fine), and my explanation of the diagonal -- the
roll-versus-pitch tie-break -- was refuted by the near-diagonals, since 1.0 + 0.7
recovers and 1.0 + 0.9 fails, both with a clear pitch margin. The real rule is
that roll *substitutes* for pitch: the ladder wants ~1.2 rad of pitch, and below
that only a near-pure pitch pose works.

Attribution for the diagonal band, since those poses end on their *backs*
(0.057 m) rather than on a stable side: re-run at gain 0.2/0.2
(`fall_ladder_passive_20260928T*`, domains 226-227), both come upright **on their
own** within 0.6-1.2 s (tilt 0.90 -> 0.05 and 1.00 -> 0.01). So a corner-rest
diagonal is not passively stable, and at the qualified 0.5 authority the ladder's
own drive is what ends it on its back -- the pose would have risen by itself. The
two low-authority runs disagree on the final state (0.280 m vs 0.057 m), so the
band is chaotic. Deliberately *not* turned into a guard rule: that would be a
control rule fitted to three chaotic samples.

Null controls close the loop, and they are the most useful table in the evidence
README (`fall_ladder_null_20260928T*`, domains 226-228, recovery disabled):

  placed pose     no recovery            gain 0.2          gain 0.5        gain 1.0
  pitch 1.4       prone 0.057 m          success 0.280 m   success 0.329 m  inverted
  diagonal .9/.9  prone 0.057 m          success 0.280 m   inverted         --
  flank 1.4       side rest 0.52/0.139   0.52/0.139        0.52-0.76/0.139 inverted

So: the pitch value is **real and large** (the null control never gets up, and
0.5 authority reaches the full nominal 0.329 m, 4 runs out of 4); the diagonal is
real at 0.2 and harmful at 0.5; and for a pure flank the ladder's measured
contribution is doing nothing or worse -- stopped or disabled the trunk rests at
0.52 rad / 0.139 m, a running ladder lands there in one run and inverts in its
post-fix repeat -- while at 1.0 authority it always inverts a pose that would
have rested stably. The next roll primitive has to change the outcome, not the
ending pose.

The most important result is a null control on the *real* use case, not a placed
pose (`fall_ladder_null_perturb_20260928Tf60*`, domains 226-230): 60 N lateral
with recovery **off** ends in the same settled side-rest (0.52 rad / 0.139 m)
3 runs out of 3, while with it **on** every run ends inverted (3.14 rad /
0.057 m), and 1.0 s / 2.0 s start delays do not help. So on every reachable
perturbation here, `enable_fall_recovery:=true` ends **worse** than `false`.
The delays localise it to the ladder's engagement, not to timing: the core's
`safe_stop` zeroes effort in *both* arms (the null rest is passive, at 0.0 Nm
from 3.75 s on), the trunk holds the null's rest for the whole waiting window,
and the inversion begins at `attempting:tuck` -- the ungated `TUCK_POSE`
waypoint PD engages on the settled 0.52 rad / 0.139 m rest and rolls it to
3.14 rad in ~0.4 s, ending `unrecoverable:tuck` in every delayed run; a repeat
in domain 229 reproduces the original to within 0.06 s on every transition.
The spike size is not the mechanism (`analyze_tuck_entry.py` ->
`tuck_entry.json`): attempts invert under engagement samples spanning
0.0-35.55 Nm, and successful get-ups clamp the same 35.55 Nm -- what differs
is the rest pose. An earlier reading of these
trials blaming the recovery's zero-effort window is superseded: no stance
drive is being lost, and `fall_recovery_start_delay_s` cannot help because it
only moves *when* the ladder engages, never *whether* it engages on a rest the
null control keeps forever. The "keep the stance drive until the attempt
starts" policy proposed alongside that reading rests on the same refuted
premise.

Refuted after that: slewing the splay *out* over the crouch so the legs can
gather under the hips. The same three trials
(`fall_ladder_gather_20260928T*`, domains 226-228) all end **inverted** again
(3.09 / 2.41 / 2.58 rad, 0.057 m): the moment the splay comes out the trunk falls
back out of the gate, so the ladder re-tucks and re-rolls twice and each cycle
ends the same way. So the 0.70-0.76 rad pose is *stable*, not a trap, and the
splay is what holds the trunk there. The change is reverted and
`test_crouch_holds_the_measured_splay_for_the_whole_phase` pins it, with the
negative result in its comment. A roll-axis stand-up needs a different primitive
(trunk up *and* feet under the hips at once), not a release schedule -- that is
the open item now (trigger latency is closed above: it is not the lever).
Rebuild `robot_lab_adapter` after Python edits: its installed
module is a copy despite `--symlink-install`, and three intermediate runs
using a stale installed module were discarded. Two more trials were lost by
editing `run_perturbation_trial.sh` while it was executing (bash reads a script
incrementally); keep ROS domains <= 230 or CycloneDDS refuses to bind. Fall
recovery remains off by default **on evidence**; what could change that is a
first phase that cannot tip a settled trunk -- a change to the primitive, not
to its schedule. Keep `go2_reverse_command_map:=inverse`, the
`go2_perturbation_*` arguments and `enable_fall_recovery` opt-in.

Open follow-up questions (item 1 now measured; the rest open, not queued work):

1. What in the tuck path flips a *settled* side-lying trunk? **Measured**: the
   ungated `TUCK_POSE` PD engaging on the rest converts into a single
   unilateral down-side foot strike -- FL 198.2 N at +28 ms and RL 151.0 N at
   +32 ms after `attempting:tuck`, with the other three feet at 0.0 N -- after
   which every foot force reads 0.0 N for the rest of the roll (the repeat run
   reaches pi with 15.2 s of no touch at all). The striking leg's hip/thigh/
   calf all clamp on the engagement sample and are damping-limited by the
   strike itself, so the strike cannot be attributed to one joint from the
   command topic; per-foot force is the finest attribution the probe publishes
   (`fall_ladder_delayed_trace_20260928Td1.0{,b}`, `..._null_trace_...Tf60`,
   `..._placed_trace_...Tpitch1.4`, domains 226-229, `TRACE_JOINTS=true
   TRACE_INTERVAL_S=0.02`, `analyze_tuck_forces.py` -> `tuck_forces.json`).
   The recovery-off null holds the rest (roll -0.518 constant, foot medians
   <= 9.2 N, zero effort) and the placed 1.4 rad pitch control loads the front
   pair *together* (30 -> 70 N, no unloading) and stands, so the settled
   side-rest is the discriminator -- now at contact granularity.
2. Does the diagonal band's harm at the qualified 0.5 authority need a guard?
   At 0.5 the ladder's own drive ends a corner-rest diagonal on its back while
   at 0.2 the same pose rights itself; this is recorded as a hazard and
   deliberately *not* turned into a guard rule, because a rule fitted to three
   chaotic samples would be over-fitting.
3. Would a first phase that cannot tip a settled trunk make the feature
   shippable? Nothing else measured can: delays do not help, the trigger is
   not the lever, and the authority axis is bounded on both sides. This is the
   condition for revisiting `enable_fall_recovery`'s default.

A 1 s zero-effort start delay was tried next. The first delayed actor trial
reported `succeeded` at 4.948 s only because the body was airborne at 0.472 m
with at most one loaded foot; it subsequently fell to 0.089 m. Recovery success
now requires height and upright tilt **plus at least three feet above 2 N for
0.5 s**. The rebuilt repeat in domain 220 recorded
`waiting → attempting → failed` at 3.796/4.612/11.604 s, ended inverted at
0.057 m and returned zero from probe/launch. The delay is another measured
negative, while the support/dwell check fixes a false success. The delay flag
`fall_recovery_start_delay_s` defaults to 0. Keep all recovery options opt-in.

Four five-case flat-ground suites now pass bounded screening. Note for future
runs: this host caps a usable `ROS_DOMAIN_ID` at about 232; higher values fail
at node creation and are a setup error, not a system result. Also check contract
topic message counts before trusting a trial — a launch override typed as a
string once killed the controller at startup and left the robot uncontrolled.

Fall *diagnosis* is now separated from fall *tuning*. `classify_fall_pose()`
reads the terminal pose from measured attitude and height as
`upright`/`collapsed`/`inverted`/`unknown`, and an attempt expiring with the
trunk past `FALL_INVERTED_TILT_RAD` (2.4 rad) reports the new terminal state
`unrecoverable` instead of `failed`. `failed` means the controller ran its
window from a recoverable pose and fell short; `unrecoverable` means the pose
itself is out of reach of standing effort. Both are terminal. The recorded
terminal poses are 35 N → upright (0.056 rad, 0.373 m), 60 N without recovery →
collapsed (0.518 rad, 0.139 m), and 60 N with the actor → inverted (3.142 rad,
0.057 m), so the actor trials are re-filed as out-of-envelope, not weak gains.

The actor was also re-mapped onto the measured per-joint Go2 gains (it had used
one flat `RECOVERY_KP = 40.0`, 2x hot on the hips and ~0.13x cold on thigh and
calf) with a 3 rad/s target slew. A valid 60 N repeat in domain 214 cut peak
measured joint velocity 5.1x, 55.31 → 10.81 rad/s, and returned
`attempting → unrecoverable` at 3.792/10.820 s — but the trunk still crossed
2.4 rad at 4.364 s and ended inverted, so **the get-up is still unqualified and
the next change must target the actor's action at a collapsed pose, not the
gains.** Do not keep tuning actuator bandwidth against this task.

One discarded defect worth remembering: the first corrected run
(`fall_invalid_numpy_type_20260925T60N/`) returned `numpy.float32` efforts,
which raised `AssertionError` in the `std_msgs/Float64MultiArray` setter and
killed the controller 0.4 s after the fall. It *looked* like a clean
non-inversion only because a dead node commands no torque. The float cast is
restored and a regression test pins the published type; treat any trial whose
contract message count collapses as invalid, not as a good result.

`R5.3` is partial: its contact-fidelity defect is fixed, but the BHL held-turn/walk
stall remains a policy fixed point and further rate/filter/contact tuning is
retired.

The tuck-entry contact question is now answered at the resolution the harness
publishes. Four traced ladder runs (`TRACE_JOINTS=true TRACE_INTERVAL_S=0.02`,
domains 226-229) record every joint's commanded effort/position/velocity, all
four foot forces and the signed trunk roll at ~50 Hz (`probe_stance.py` now
emits signed `roll_rad`/`pitch_rad`); `analyze_tuck_forces.py` ->
`tuck_forces.json` reads them. The 60 N delayed tucks convert into a single
unilateral down-side foot strike (FL 198.2 N at +28 ms; RL 151.0 N at +32 ms;
other feet 0.0 N), the whole foot set then reads 0.0 N for the rest of the
roll (the `b` run contact-free to pi, 15.2 s), and the striking leg's three
joints clamp together -- so the strike pins to one foot, not to one joint.
The recovery-off null holds the same rest (roll -0.518, foot medians
<= 9.2 N, zero effort) and the placed 1.4 rad pitch control loads both front
feet together (30 -> 70 N, no unloading) and stands. The traced trials ran
with `tracked_modified_files_at_launch: 0`; `test_r5_2_go2_tuck_forces.py`
pins the pattern in the fast tier.

The current fast check is 619 passed after adding the Go2 core, velocity and
recovery adapter tests, the fall-pose classification, `unrecoverable`
terminal-state and actor gain/slew parity tests, and the tuck-entry and
tuck-force attribution tests to the CI fast tier; the latest map suite is 35
passed. These are scoped checks, not a platform-wide qualification. Start with
[`docs/WORKFLOW.md`](WORKFLOW.md) and the [Go2 tutorial](tutorials/go2.md).

The later P4 camera helper uses ROS typed byte arrays with identical serialized
RGB/depth. Four wire cases, 151 sourced integration checks and a new physical
Labbot hospital route pass. Native-step profiling is retained; actual clock
windows stay about 0.13×, so broader MuJoCo optimization remains open. See
[the exact timing/source stages](status/evidence/extensions-finish-2026-10-08/mujoco-hospital-performance/README.md).
