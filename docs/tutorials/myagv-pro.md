# Elephant Robotics myAGV Pro

The normal installed catalog now includes the complete official myAGV Pro
CAD base, from Elephant Robotics' BSD-3-Clause
[ROS 2 Humble source](https://github.com/elephantrobotics/agv_pro_ros2/tree/d3851c768d2e887eef7ad79fc4dcb9a928b070ac).
It is a four-wheel omnidirectional robot. Its source wheel names do not match
their geometric corners; the adapter resolves those positions explicitly.
It is grouped as one complete robot family, rather than listing its wheel
and sensor parts separately.

## Run

1. Open **Launch → Mobile robots → Four-wheel mecanum base**.
2. Choose **Elephant Robotics myAGV Pro** and its official CAD variant.
3. Choose **Gazebo**, **Display** and `nav_empty` for the measured starting case.
4. Run the automatically filled command. Use the Drive column for forward,
   reverse, turning, strafe, WASD/joystick and Stop. Existing latched button
   behaviour and incremental speed controls apply.
5. For localization, SLAM, 3D SLAM or navigation, first enable **Experimental
   imported-asset modes**. Algorithms and commands fill automatically. These
   pipelines remain experimental; a named physical screen is not universal
   map or mode qualification.

```bash
source scripts/ssd_env.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_elephant_myagv_pro simulator:=gazebo \
  mode:=display map_name:=nav_empty
```

For experimental navigation, use `mode:=nav allow_experimental_assets:=true`.
Choose a land world with its matching registered 2D occupancy map. Display can
also select no map.

### MuJoCo, PyBullet and Isaac: the roller variant

Gazebo uses the official CAD wheels with a directional-friction contact model
that only Gazebo has. The other three simulators use a separate variant,
**`asset_elephant_myagv_pro_rollers`**: each wheel keeps the vendor visual and
its original mass and inertia, split into a core and 15 free passive rollers
(FUJI mecanum geometry, MIT). In the GUI pick the same robot family and its
*physical rollers* variant, then MuJoCo, PyBullet or Isaac:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_elephant_myagv_pro_rollers simulator:=isaac \
  mode:=display map_name:=nav_empty
```

Forward, reverse, strafe, turn, Stop and publisher loss are measured in all
three; a full Nav2 mission (detour, cancel, resume, near-obstacle goal) passed in
PyBullet ([evidence](../status/evidence/myagv-pro-2026-11-12/README.md)).
Navigation there also needs `allow_experimental_assets:=true`.

### With the myCobot Pro630 arm

Elephant Robotics sells the myAGV Pro with its six-axis **myCobot Pro630**
on the deck. **`asset_elephant_myagv_pro_pro630`** is that robot: the roller
base above plus the official arm description from
[`elephantrobotics/mycobot_ros2`](https://github.com/elephantrobotics/mycobot_ros2/tree/d42ff61a78122c79246623391540d75738b03b23)
(BSD-2-Clause). It runs in MuJoCo, PyBullet and Isaac.

1. Open **Launch → Mobile manipulators → Arm on omnidirectional base** and
   choose **elephant_myagv_pro630**.
2. Choose MuJoCo, PyBullet or Isaac, **Display** and `nav_empty`, and run.
3. The control column opens the **Mobile arm** page: one row per joint
   (J1–J6) with a target field, − / + jog, Apply and a slider. **Home**
   returns every joint to zero (the arm upright); **Stop / hold** holds the
   measured joints. The Drive page still drives the base.

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_elephant_myagv_pro_pro630 simulator:=pybullet \
  mode:=display map_name:=nav_empty
```

Rules the page and the plant enforce:

- Only Apply, Jog and Home move the arm; editing or dragging sends nothing.
- While any joint moves (or still settles after spawn), the base refuses
  drive commands. While the base moves, an arm command is refused and the arm
  holds. The page shows *Base Drive available / inhibited*.
- The page sends a heartbeat at 10 Hz. Without one for 0.5 s the plant holds
  the measured joints, as it does on Stop, on leaving the page, or on any
  change of robot, simulator, mode or map.

The vendor publishes no Pro630 weight, joint speeds or mount position, and
its description has no inertias. The lab declares them: 8 kg spread over the
links by volume, 1 rad/s per joint, torque caps sized for the rated 2 kg
payload, and the arm centred on the deck rails. Treat arm dynamics as
estimates. Measured drive and arm screens for all three simulators,
and the live GUI run, are in the
[evidence](../status/evidence/myagv-pro-2026-11-12/README.md#myagv-pro--mycobot-pro630-r143-2026-11-13).

The existing Registry preview opens this complete source model inside the GUI.
**Learn & diagnose → Documentation library** includes this page. Health uses
the same task ledger as the roadmap; prototype pipelines and measured missions
remain distinct.

### Use the F100 gripper in MuJoCo

In **Launch → Mobile manipulators**, choose **Elephant Robotics myAGV Pro +
myCobot Pro630 → Pro630 with vendor F100 gripper**. Choose **MuJoCo**,
**Display**, and `nav_empty`. **Mobile arm → Gripper** has **Open**, **Close**,
and a position slider for the single jaw motor. Enter a gap in millimetres
and click **Set opening (mm)** for an intermediate position. The estimated
opening uses the measured shaft angle and the vendor CAD pad spacing. The
page shows the left and right normal forces when either pad contacts a loose
object in MuJoCo. The five followers move through the mechanical coupling.
**Stop / hold**, the heartbeat and the base-motion
interlock apply to the gripper as well.

Both Pro630 variants offer **Tool pose in robot base** in MuJoCo. Copy the
current pose, adjust XYZ in `base_footprint`, then press **Plan pose** and
**Execute plan**. The reported frame `pro630_link6` is the flange. On the F100
variant, plans hold the gripper while solving and collision-checking the six
arm joints. Use **Open / Close** separately when the arm is stationary.

The F100 uses the vendor's Pro630 flange and CAD. The inner pads are
separate collision meshes. The fixed TF frame `pro630_f100_grasp_reference`
marks the pad midpoint at a nominal 40.6 mm opening. The jaw linkage shifts
that midpoint as the opening changes. Robot Lab uses a 0.8 Nm motor cap,
0.5 rad/s reference cap and declared model damping. The successful MuJoCo
missions below qualify the short-block fixture.
[Pinned vendor source](https://github.com/elephantrobotics/mycobot_ros2/tree/b8176c264e583b073e1c4293c2edb1241b20e1aa/mycobot_pro/mycobotpro630_gazeboros2) · [MuJoCo evidence](../status/evidence/r143-pro630-f100-2026-11-20/README.md).

#### Experimental fetch with the F100

Select **Mobile fetch lab → Short block for F100**. Turn on **Enable
experimental robot workflows**, run the F100 variant in **MuJoCo → Display**, and open
**Mobile arm → Fetch**. Select `fetch_block` and `drop_table`. The
candidate defaults to a 50 mm lift after reaching over the short block.
It uses the measured pad loads and object motion to check the grasp, and
stops if it loses custody on the way to the drop table. The variant uses
the same saved occupancy grid as the original fetch lab because the
tables and floor have the same geometry. One full GUI run lifted the block
46.3 mm, carried it to the drop table, released it and backed away. This
result covers the short-block map in MuJoCo Display with straight transport.
[Completed fetch evidence](../status/evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-fetch).

**PyBullet → Display** also supports the jaw controls. In the normal GUI
on `nav_empty`, Open, Close and the calibrated 54 mm opening completed
with all five passive followers. Isaac Display on the same map also
measured both presets and 53.995 mm for a 54 mm opening command. In a
private short-block trial, PyBullet lifted 46.2 mm and stopped when the
right pad lost contact during carry. Isaac stopped at a one-sided grasp.
The installed GUI reports both loaded workflows as experimental.
[Measured PyBullet presets](../status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-gripper-confirmed.json) · [Measured Isaac presets](../status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-gripper-confirmed.json).
[PyBullet carry receipt](../status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-loaded-carry-pad-loss.json) · [Isaac closure receipt](../status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-reanchor-one-sided-closure.json).

For a loaded experiment, select **Display**, **Mobile fetch lab → Short
block for F100**, and **Enable experimental robot workflows**. PyBullet
uses the calibrated passive linkage, ramped carry and precision docking
recovery. Its complete run lifted 44.3 mm and backed away 0.571 m after
release. Isaac uses stopped open-jaw alignment and bounded actual-pose
gravity compensation. Its complete run aligned to 0.96 mm, lifted 47.5 mm,
released onto the drop table and cleared it by 0.577 m in 894.03 seconds.
The [Isaac repeat](../status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-fetch-repeat-2026-12-20.json)
completed in 776.93 s, including withdrawal. Allow 15–25 minutes on the Jetson.
[PyBullet full fetch](../status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-full-fetch-2026-11-27.json) · [Isaac full fetch](../status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-full-fetch-2026-11-28.json).

To try Nav2 transport, keep the same experimental profile and map and
select **MuJoCo → Navigation**. **Run fetch** becomes available when the Nav2 transit
action and articulation feedback are ready. The loaded leg waits for both
costmaps to confirm the payload footprint. The GUI recorded a complete
DWB and AMCL fetch on this specific map. Nav2 yields to final docking after
the owned action stops and the base settles. Keep **Enable experimental
robot workflows** on to use the Fetch panel.
[Measured Navigation fetch](../status/evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-navigation-fetch).

**PyBullet → Navigation** is available with experimental workflows enabled.
The GUI fills in A*, DWB, AMCL and the holonomic controller. Wait for
Nav2 activation before pressing **Run fetch**. Both costmaps must confirm
the loaded footprint. Watch the two pad loads during the turn. In the
[first loaded Nav2 leg](../status/evidence/r143-pro630-f100-2026-11-20/pybullet-navigation-pad-loss-2026-12-20.json)
the right jaw took the load and the pad lost contact, so the robot stopped.
The experimental PyBullet planner now limits translation to 0.075 m/s
and rotation to 0.15 rad/s. The [full Navigation delivery](../status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery)
finished in about nine minutes using simulator feedback for docking.
Select **Simulator truth**, `fetch_block` and `drop_table` for the same
pickup request. Nav2 steers the loaded transit leg. The current controller
then uses [laser docking](#check-table-alignment-in-navigation). The
[first two laser runs](../status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-centerline-dropout)
stopped when the laser lost the delivery edge. The [open-room retry](../status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-localized-delivery)
with centered rays completed the delivery in 513 s. Watch for **Loaded Nav2 goal handed off
to direct docking** and check peak movement during withdrawal.
If the panel reports a retained loaded
footprint, restart the simulation before retrying.
Use **PyBullet → Display** to reproduce the
[direct delivery](../status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-fetch-repeat-2026-12-19.json).

To repeat the loaded Isaac experiment from a sourced workspace, run the
same GUI workflow with its qualifier. The output directory must be new.
Use the SSD runtime directory and run one physics trial at a time.

```bash
source scripts/ssd_env.sh
xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py \
  --robot asset_elephant_myagv_pro_pro630_f100 \
  --simulator isaac --mode display --map mobile_fetch_lab_f100 \
  --experimental --pick-place fetch_block drop_table --task-timeout 1500 \
  --output "$ROBOT_LAB_RUNTIME_ROOT/f100-isaac-gui"
```

Use `--simulator pybullet` for the PyBullet experiment. The run records the
resolved GUI command and profiles in `launch-profile.json`, observed stage
changes in `task-stages.jsonl` and the terminal measured result in
`report.json`.

#### Gazebo Harmonic development run

The F100 Gazebo Display option uses Harmonic with Bullet Featherstone.
Provision the isolated overlay with `scripts/provision_harmonic_ros2_control.sh`
and source the workspace and `scripts/ssd_env.sh`. In the Launch tab,
enable **Experimental robot workflows**, select **Pro630 with vendor F100
gripper**, **Gazebo**, **Display**, and **Mobile fetch lab → Short block
for F100**. The same option accepts the empty navigation arena and no map.
Use the **Drive** and **Mobile arm** panels for manual control. The
registered short-block world also publishes independent object pose feedback.

For the [unloaded drive check](../status/evidence/r143-pro630-f100-2026-11-20/README.md#reproduce-the-workcell-drive-check),
start a separate simulation with the supplied command. It drives forward,
stops and strafes through the same keyboard mux as the GUI. Compare
`lateral_at_release_m` and `lateral_y_m` with the 0.15 m target. Both
must exceed it. The `wheels` section estimates travel without slip from
the measured hub rotations. Compare it with chassis motion to see how
much traction is lost. After the strafe the robot pivots for 12 seconds
at 0.15 rad/s, then stops. Inspect `turn.angle_rad` against the requested
1.8 rad and `turn.halt_rotation_rad` for drift. A translation pass alone
does not qualify the turn. Keep the default 1000 Hz physics rate.
The launch pose keeps the arm upright for this check. Extending the
arm reduces the permitted turn correction. Do the drive check in a
fresh simulation before trying a loaded fetch.

The [roller settings and yaw correction](../status/evidence/r143-pro630-f100-2026-11-20/README.md#turning-with-the-block-and-settling-the-wrist)
apply only in this workcell. Before departure the fetch checks for a
fresh `pro630_link6` pose on `/simulation/link_poses`. Before closure,
the arm can correct the measured tool position while the jaws are open.
A missing or stale pose blocks alignment. After an adapter upgrade,
rebuild `robot_lab_adapter` and source the new install before launching.

For **Mobile fetch lab → Short block for F100**, **Mobile arm** also offers
experimental **Run fetch** with `fetch_block` and `drop_table`. The mounted
assisted test measured at least 2.682 N on each dedicated pad through
carry, then 0.392 N on the delivery support after release. The shared ROS
test observed both pad loads and stopped the loaded drive on follower
deviation. In the GUI workcell the gripper slows its closure and holds
the current shaft command when both pads report at least 0.7 N on the
selected block. It checks three independent contact samples, object
stability and follower alignment before lift. The [December 20 GUI run](../status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-fetch-2026-12-20.json)
lifted the block 46.2 mm, turned, delivered it to the table and drove
clear. Allow about ten minutes on this Jetson. The run used simulator
object poses and direct drive. Navigation on this backend and other
payloads remain unqualified.
[Setup and measured results](../status/evidence/r143-pro630-f100-2026-11-20/README.md#mounted-harmonic-test).

#### Compare the open and walled rooms

In **Launch**, select **Mobile fetch lab**, then choose either
**Short block for F100** or **Short block for F100 · walled room**.
Start with the **walled room**. In [one PyBullet comparison](../status/evidence/r143-pro630-f100-2026-11-20/README.md#december-21-pybullet-navigation)
both deliveries passed, with 19.6 mm of AMCL error at the handoff scan
in the walled room and 128.7 mm in the open room.

Both put the same 40 g block on the pickup table. The walled room adds
four walls, a cabinet and a pillar. It uses the same static grid as the
tall-block walled room. The loose block belongs only in the physics scene.

For a comparison, use **PyBullet → Navigation**, enable experimental
workflows and keep **Simulator truth** as the object pose source. Use
the same request in a fresh simulation for each room. While Nav2 owns
the goal, **Mobile arm** shows the last matched scan error and how
many simulation seconds have elapsed since that reading. After the loaded
handoff and docking, compare **AMCL error at scan** with **Base movement
from scan to stop**. The first value compares the estimated pose and
simulator pose at one timestamp. The second reports how far the robot
moved afterwards. Both are omitted when simulator poses cannot bracket
the reading. A missing result is not a zero error.

For the PyBullet Navigation profile, the controller keeps sending
drive commands while the simulator is slow. The loaded speed ramp
advances with physics time. A stop command still takes effect immediately.

The open F100 room now uses a beam model to compare ranges to the
first face of each table. In [one MuJoCo comparison](../status/evidence/r143-pro630-f100-2026-11-20/README.md#open-room-laser-model),
handoff error fell from 123.0 mm to 6.2 mm. Verify the active setting
with `ros2 param get /amcl laser_model_type`. Expect `beam` for the
open F100 room and `likelihood_field` for its walled variant.
Room settings live in `robot_lab_localization/config/robots/<robot>/<map>.yaml`.
They override the robot defaults before launch applies the initial pose,
base frame and motion model. Rebuild `robot_lab_localization` after
adding a file.

If the arm stops above the block, check **projected tool shift** and
**object shift**. The first is the effect of base motion on the tool
position. The second is movement of the block on the pickup table.
The PyBullet Navigation profile leaves 15 mm of spare reach and
uses friction anchors at the passive rollers' ground contacts.
The rollers are still free to turn.

To measure each phase, open a second terminal in the same ROS domain
before launching the GUI session. Source ROS and the workspace there,
then run the observer once per room. It listens to `/scan`, `/amcl_pose`,
`/odom/ground_truth` and `/pick_place/state`. It exits when the first
task returns to idle or the time limit expires.

```bash
source scripts/ssd_env.sh
run_dir=$(mktemp -d "$ROBOT_LAB_RUNTIME_ROOT/fetch-observations.XXXXXXXX")
python3 scripts/observe_fetch_localization.py --record "$run_dir/poses.jsonl" --seconds 1200 > "$run_dir/comparison.json"
python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["phases"])' "$run_dir/comparison.json"
```

Compare `to_object` and `carry` separately. Check the sample counts,
median lidar returns and median error in metres. Only estimates with
matching simulator timestamps or a bracketing interval of 150 ms or
less are included. Phase labels follow the most recent task message.
An empty match set gives exit code 1. Replay a recording offline with
`python3 scripts/observe_fetch_localization.py --replay "$run_dir/poses.jsonl"`.
If the run includes live panel updates, the report also lists
`panel.readings` and `panel.matched`. Compare `panel.max_difference_m`
with the display precision of 0.1 mm. This measures agreement between
the panel and the observer, separate from the robot's localization error.
Use the fetch result itself to check delivery and withdrawal.

### Measure the pickup with the overhead camera

In either **Short block for F100** room, choose the experimental F100
profile, then **MuJoCo** or **PyBullet** and **Navigation** or **Display**.
For **Gazebo Harmonic** and **Isaac**, choose **Display**. In Gazebo
the pickup camera starts streaming when you open the preview or the
robot reaches the table. The isolated server uses Ogre2 with EGL even
when the Gazebo window is closed. To check the bridge while the preview
is open, run `ros2 topic hz /pickup_camera/depth/image_raw` in the
same ROS domain. The sensor rate is 5 Hz in simulation time.

Start with the open room on Gazebo. The [recorded run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-gazebo-harmonic)
took about nine minutes on this Jetson. During **align_grasp** the wrist
can rise and shift before descending. Allow time for five stable samples.
If the follower interlock stops the task, inspect both pad forces and
the reported follower error before retrying in a fresh session.

On Isaac, the table view uses its
second camera slot, so a custom profile cannot request a wrist camera
at the same time. Close the preview when you finish inspecting the
table to avoid rendering extra frames during the carry.
On Isaac the controller checks tool alignment before closing. A
correction uses the same camera estimate. If the object has moved,
restart with a clear view of the pickup table.

Start with the open room on Isaac. The [measured Display run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-isaac)
took about 17 minutes on this Jetson. The jaws rose and shifted before
closing. Look for `align_grasp` in the result to see the corrected
error. This route uses direct drive. The walled Isaac option is still
experimental and awaits a live camera delivery.

Select **Object pose → RGB-D camera** in **Mobile arm**. Choose
`fetch_block` and `drop_table`, then **Run fetch**. Keep the red top
surface visible. Once the robot docks, the task waits for consecutive
RGB and depth samples and checks the measured block dimensions. A missing
or unstable observation stops the task. The camera estimate supplies the
grasp pose. The place pose uses the grasp offset and measured tool motion.

If **Run fetch** is disabled while waiting for an object pose, check
`ros2 topic hz /simulation/free_bodies`. The start button needs a
sample from the last half second. Even a camera-guided fetch uses
simulator feedback to check movement of the block.

Enable **Show overhead pickup camera** to see the table in the panel.
The arm can obscure the block during closure. The pose is measured
before the arm reaches across the table. Hide the preview to stop its
image subscription. The fetch still requests images when needed.

Check the frame spread and the difference between the estimate and
simulator feedback in the result. A stable fit alone does not prove a
secure grasp. The PyBullet F100 waits for at least 1 N of load on each
pad over three samples before lifting. For the default 50 mm lift the
block must rise more than 40 mm.

This camera looks down at the pickup table from 0.97 m above the floor.
Use `/pickup_camera/rgb/image_raw`, `/pickup_camera/depth/image_raw` and
`/pickup_camera/rgb/camera_info` for inspection. The camera measures the block at
pickup only. MuJoCo, PyBullet and Isaac keep the onboard view on `/oakd`.

### Check table alignment in Navigation

In **MuJoCo** or **PyBullet**, run the experimental F100 in **Navigation**
and use **Run fetch** in a short-block or short-can room. Watch the **Mobile arm**
status as the base approaches each table. The sensor is independent of
the **Object pose** menu. You can compare the two pickup options with
the same laser docking controller.

With overhead RGB-D the robot now looks twice. It stays still for
three consistent estimates before planning where to park. A detection
off the expected table stops the request. After docking it requires
new images for the grasp. **RGB-D before drive vs at pickup** shows
the distance between those two estimates. Camera uncertainty and
object motion can both contribute to that difference.

1. Nav2 handles longer transit legs. **Map approach** shows how old
   the latest transform from `map` to the base is, in simulation time.
   The base uses it to turn and approach until it sees the whole table
   edge. A missing transform or one over 450 ms old stops the approach.
   Check **TF** in RViz for the chain from `map` through `odom` to
   `base_footprint`. After 12 seconds without recovery the request fails.
2. **Table edge** shows the number of laser returns and visible span.
   Both tables are 1 m wide on the approach side. The controller checks
   the measured width against the map and uses the ends to estimate
   sideways error. **Laser docking** can strafe while correcting heading.
   A complete edge is mandatory for the last 12 cm.
3. Before moving the arm, the controller stops and waits for another
   scan. If it loses the edge or the scan goes stale, the base stops.
   After 12 seconds without a usable scan the task fails. Check for an
   unobstructed edge and a current `laser_link` scan before retrying.
4. **Pickup laser dock vs simulator** and **Delivery laser dock vs
   simulator** compare the stopped base estimate with simulation feedback.
   These values measure estimation error. The live position error during
   approach measures remaining distance to the target.
5. While reversing, the robot reacquires the same edge and measures
   its distance from the table. Watch **Table edge** again as the robot
   backs away after lift and after release. A lost edge stops the base.

The arm planner still uses the simulated base pose. Simulator feedback
also checks the initial support, payload and safety limits. Display
uses direct driving throughout.

In [MuJoCo Navigation](../status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-mujoco)
the robot completed a camera-guided delivery in each room. Allow about
four minutes on this Jetson. In the [walled laser run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#walled-approach-and-reverse-travel)
the controller acquired the table edges over 60 cm from each goal. Check
the two reverse legs separately in the result. The overhead camera shares the onboard
camera's simulation timestamp. MuJoCo highlights make the red top
appear paler, so the object detector uses a separate saturation range
for this renderer. If the preview is blank, check the OpenGL context
and try `MUJOCO_GL=egl` for headless rendering.

The [PyBullet walled-room Navigation run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-pybullet)
used three frames, lifted the block 47 mm, delivered it and backed away.
The [open room](../status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-open-room-delivery)
also completed a camera-guided delivery, with 8.0 mm of AMCL error
at handoff. Allow about nine minutes on this Jetson. PyBullet Display
camera delivery still needs a live check.

### Try the short can

1. Select the Pro630 with F100, enable experimental assets and choose
   **Mobile fetch lab → Short can for F100 · walled room**. The map ID
   is `mobile_fetch_lab_f100_can_walled`. Use **MuJoCo** or **PyBullet**
   for Navigation. The Harmonic and Isaac integrations use Display.
2. Start the session. In **Mobile arm** select `fetch_can`, `drop_table`
   and the overhead RGB-D option. Check that the red lid is visible
   in the pickup preview. Wait for navigation to become ready before
   pressing **Run fetch**.
3. Check both pad contacts during lift and transport. After release,
   check the withdrawal measurement and make sure the can remains
   upright on the table. The block receipts only cover `fetch_block`.

In **Gazebo Display**, watch the pad forces. The [first can lift](../status/evidence/r143-pro630-f100-2026-11-20/README.md#harmonic-short-can)
stopped when the right pad lost contact. The revised grip requires
1.65 N on each pad before lift and targets 2 N during a bilateral close.
The last run lost contact even at reduced lift speed. The next run will
pause lift immediately on contact loss. Treat this as an experiment.

The [MuJoCo Navigation delivery](../status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-in-the-walled-room)
took about four minutes on this Jetson. Look for three frames before
driving, a fresh observation after docking, a lift over 40 mm and
a verified withdrawal. The measured lift was 46.8 mm. During transport,
watch **Peak movement relative to base**. The can reached 24 mm of the
30 mm limit. Report a stopped run separately if the gripper slips.
The MuJoCo profile tries a +90° wrist angle first and waits for three
contact samples at or above 2 N per pad before lifting the can.

The [PyBullet Navigation run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-short-can)
took about eight and a half minutes. The robot lifted the can 42 mm and
the peak movement during carry was 6.1 mm. Both results predate the change
to laser-based placement. The current controller uses the final delivery
scan to position the arm in the horizontal plane. If the laser fit is stale or
disagrees with the base beyond the docking tolerance, the arm stays put.

The [MuJoCo repeat with laser placement](../status/evidence/r143-pro630-f100-2026-11-20/README.md#planning-placement-from-the-delivery-scan)
finished in 243.26 s. In the GUI qualifier report, check
`localized_fetch_verified`. Compare the two sets of `accepted_stamps_s`
with the pickup laser stop. The placement plan's `place_base_laser_stamp_s`
should match the stopped delivery scan.

New overhead Navigation runs also need a clear view of the **drop table**
while parked at the pickup table. The first edge gives distance and heading.
The perpendicular edge tells the robot how far sideways to reach. In
**Mobile arm**, look for the return count and lateral correction after
the run. A missing edge stops the arm. Check that the laser can see both
tables and that the base has stopped. In the GUI qualifier report,
`laser_arm_plans_verified` checks the scans against the planned bases.
The [MuJoCo two-table run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#two-table-pickup-and-scan-based-placement)
used 39 returns from the drop table and completed delivery in 228.63 s.

On these flat F100 maps **Mobile arm** now reports the calibrated base
height at each stop and its difference from the simulator. A difference
over 1 mm blocks the arm plan. Keep the matching robot, floor and load
when using this calibration. The simulator still checks motion and
payload safety. The [calibrated MuJoCo trial](../status/evidence/r143-pro630-f100-2026-11-20/README.md#calibrated-height)
completed a 46.4 mm lift, loaded handoff, placement and withdrawal.

The 40 g can is 40 mm across and 90 mm tall. Its round lid is fitted
as a circle. The tables and walls match the walled block room, so both
use the same occupancy grid. The movable objects stay out of that grid.

To try the can, select the experimental **Pro 630 F100** variant,
**Display**, **PyBullet**, **MuJoCo** or **Isaac**, and
`mobile_fetch_lab_f100_can_walled`. In **Mobile arm**, use the RGB-D
pose source, `fetch_can` and `drop_table`. Start the delivery and leave
Drive idle through withdrawal. Check the task result after the base clears
the table. [PyBullet](../status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-across-simulators-on-december-27)
and [MuJoCo and Isaac](../status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-on-december-28)
completed this sequence.
The launch status shows **Trial stopped** for a recorded interruption
or **Repeat stopped** if an earlier run succeeded on the same model,
backend, map and mode. The robot details include the failure report path.
These messages leave the experimental launch command available.

### Read the loaded Navigation footprint

In **PyBullet Navigation**, use the same can, room and delivery table.
After lift, look in **Mobile arm** for the blue polygon requested from
Nav2 and the amber circle around the carried can. The arrow shows the
base forward direction. Select **Zoom in on load** to inspect clearance.
The circle accounts for the object size, pose uncertainty and allowed
movement during transport. It follows the pickup camera measurement
through the measured gripper motion. A simulator disagreement can stop
the task. The simulator still supplies independent safety checks.

Wait for **Both costmaps confirmed** before expecting loaded travel.
**Recorded request** shows a previous handoff after the task finishes.
It does not indicate current costmap readiness. The [December 28 run](../status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-on-december-28)
used a 98.15 mm load radius and delivered in 558.27 s. For an automated
repeat check `camera_footprint_verified` alongside `localized_fetch_verified`
and `withdrawal_verified`. [MuJoCo delivered in 218.32 s](../status/evidence/r143-pro630-f100-2026-11-20/mujoco-nav-can8-2026-12-28.json)
with both costmaps confirmed. Check `encoder_carry_verified` as well.
A later PyBullet run stopped at 31.9 mm of encoder-estimated motion.
If the GUI reports a retained loaded footprint, restart the simulation
before issuing another fetch request.

The new transport monitor keeps the blue polygon and amber circle
fixed in the robot frame. A green ring within that view tracks where
the load would be if it stayed rigidly attached to the measured gripper.
Select **Zoom in on load** for a closer look. After the run the ring
shows the last recorded estimate. **Peak movement from arm encoders**
includes vertical motion. This estimate cannot detect an object sliding
through stationary fingers. Compare it with the pressure shift and
the separately measured object movement relative to the chassis.

The controller stops if the estimate moves more than 30 mm from lift,
if arm data is stale or if the encoder timestamp moves backwards.
For new runs look for `encoder_carry_verified` in the GUI qualifier
report. The check recomputes peak displacement from the stored tool
pose. The December 28 PyBullet delivery predates this monitor.

### Regenerate the workcells

To regenerate the three walled fixtures from source and refresh the installed
map files, run these commands from the sourced workspace.

```bash
source scripts/ssd_env.sh
python3 scripts/generate_mobile_fetch_lab_walled.py
python3 src/robot_lab_maps/tools/gen_mjcf_worlds.py --map mobile_fetch_lab_walled \
  --map mobile_fetch_lab_f100_walled --map mobile_fetch_lab_f100_can_walled
colcon build --symlink-install --packages-select robot_lab_maps robot_lab_registry robot_lab_adapter robot_lab_bringup robot_lab_gui robot_lab_pybullet robot_lab_mujoco robot_lab_isaac robot_lab_robots robot_lab_utils robot_lab_localization
source install/setup.bash
```

#### Read the carry feedback

On **Mobile arm**, watch **Measured lift** when the robot leaves the
pickup table. **Peak movement relative to base** tracks the largest
change in the payload's position in the chassis frame during this carry.
It can increase as the arm flexes or the payload slips.

**Peak contact shift** reports how far the centre
of pressure on each pad has moved since the first two-sided contact sample
during transport. Each measurement uses the moving pad as its reference.
If the arm flexes with a steady grip, the chassis reading may increase
while both pad readings stay small. A rolling can or a change in contact
load can move the pressure centre. This reading alone cannot prove slip.

MuJoCo, PyBullet and Isaac have recorded this measurement. Gazebo
still needs a successful carry. Isaac uses the named pad
colliders and ignores contacts elsewhere on the jaw. Gazebo requires
the same sensor timestamp on both pads and the scene transforms. If
these measurements are missing, the GUI leaves the shift out.

After a carry ends, the panel keeps its peak movement readings. On an
interrupted carry it also shows **Last pad force** if both readings were
available and fresh at the stop. The saved result keeps this information
in `interrupted_carry` separately from completed delivery stages.

**Pad force** shows left and right contact loads in newtons for the
selected payload. A measured zero means that pad has no load. The line
disappears if either reading is missing or the feedback goes stale.
A load elsewhere on the jaw cannot count as a pad load. After placement,
check the reported payload movement while backing away. A canceled Nav2
action can be a planned handoff for direct docking, so check the final
delivery result as well as the action status.

## How control and sensing connect

```mermaid
flowchart LR
    GUI[Drive / WASD / joystick] --> Mux[Twist mux]
    Nav[Nav2 commands] --> Mux
    Mux --> Relay[Stamped twist relay]
    Relay --> Control[Native holonomic controller]
    Control --> Wheels[Four wheel velocity interfaces]
    Wheels --> Physics[Gazebo native physics]
    Physics --> Joints[Measured wheel and passive-joint states]
    Joints --> Control
    Joints --> TF[Robot state publisher / RViz]
    Physics --> Sensors[LiDAR / IMU / RGB-D]
    Sensors --> Bridge[ROS bridge]
    Bridge --> Estimate[Wheel-IMU estimation / AMCL / mapping]
    Estimate --> Nav
    Physics --> Truth[Separate ground-truth odometry]
```

The physical contact model drives the body; neither the controller nor its
odometry moves the root pose. Command loss expires the wheel controller's
wall-clock lease. A common scale factor bounds combined forward/strafe/yaw
commands at 8 rad/s per wheel while preserving their twist direction.

The source visual meshes, original body masses/inertias and sensor mounts
are retained. The lab declares these simulation changes:

- Cylindrical wheel envelopes of 0.0762 m radius and directional contact
  replace rigid STL roller collisions. The vendor's Gazebo sample uses
  0.05 m despite the approximately 0.152 m CAD wheel diameter.
- Four passive vertical compliance joints distribute tire contact. They have
  ±12 mm travel, 10,000 N/m stiffness and 100 N·s/m damping, with 0.02 kg of
  added carriers. These are lab approximations, not vendor suspension claims.
  Their measured states are published for correct wheel TF; they are not driven.
- Conservative simulation limits are 5 N·m motor effort, 8 rad/s wheel speed,
  0.3 m/s per translation axis and 0.4 rad/s yaw. These are not hardware ratings.
- Native simulated LiDAR/IMU/RGB-D instruments use the original source frame
  mounts. The camera is a declared lab sensor model, not a calibrated vendor
  camera. The broken joint/controller names in the vendor Gazebo example are
  replaced by the actual source joint names and the existing bounded controller.

The source CAD model has about **20.316 kg**, while the
[hardware product table](https://github.com/elephantrobotics/myagvPro_docs/blob/d2b23d72fa92ce322e9c39617ca04d40685c6f62/MYAGV_PRO_EN/2-ProductFeature/2.1-BasicEdition.md)
lists 40 kg. The discrepancy is unresolved. This integration preserves the
published model rather than presenting it as calibrated hardware dynamics.

## Measured scope and remaining work

One actual Gazebo `nav_empty` Display run measured forward/reverse, 0.25 m/s
strafe, about 0.234 rad/s turn, neutral hold and command-loss stop. Eight real
camera frames, eight LiDAR messages and measured drive/passive-joint feedback
were recorded. Publisher-loss travel was about 0.11 m with zero final speed.

Navigation receipts and negative runs are kept in the
[integration evidence](../status/evidence/myagv-pro-2026-11-12/README.md).
Other maps, furnished obstacle routes, reset/loss histories, calibrated tire
and mass dynamics, hardware serial/charging operation, a Pro630 gripper and
mobile pick-and-place remain separate work. The Basic and
Visual-Navigation product editions are not duplicated as falsely qualified
simulation profiles.

## Install on another host

Assets are already downloaded on this host. Provisioning is an installation
step, with no GUI download requirement:

```bash
python3 scripts/provision_myagv_pro.py --download                    # Gazebo variant
python3 scripts/provision_myagv_pro.py --download --variant rollers  # MuJoCo / PyBullet / Isaac
python3 scripts/provision_myagv_pro.py --download --variant pro630   # with the Pro630 arm
python3 scripts/provision_myagv_pro.py --download --variant pro630-f100
```

Both Pro630 variants also need `trimesh`, `pycollada`, `scipy` and
`pybullet` for Collada mesh conversion, link inertias and the payload
torque estimate.

Source checkouts, CAD assets, generated URDF/SDF, license, resource hashes,
contact/control recipe and installation receipts stay under
`$ROBOT_LAB_RUNTIME_ROOT/external_assets/` on the SSD. Re-provisioning rejects
edited source checkouts. The incorrect incoming two-wheel prototype is
preserved in the SSD integration directory; it is not registered as myAGV Pro.

For agents: keep R14.2 ahead of other implementation tasks. Preserve the
geometric corner mapping, source CAD/inertias, source sensor frames, observed
passive joints, compiled contact-direction checks and matching Nav2 goal
thresholds. Portable wheel physics is required before enabling another
backend. Use real body/sensor feedback when adding support claims. For the
Pro630, keep the source arm kinematics/limits, the declared estimates in
`robot_lab_utils/myagv_pro630.py` and the per-profile `base_motion_limits`.
