# Pick and place with a URDF arm (PyBullet, MuJoCo, Isaac and Gazebo)

A backend-neutral pick and place for URDF arms whose profile has a
`pick_place` block. The workflow is experimental. TIAGo can also use
configured RGB-D targets for the grasp. The catalog includes:

- the robot_assets Franka Panda (`asset_franka_panda_panda`), a fixed arm;
- the official PAL TIAGo (`asset_pal_tiago`), a mobile manipulator, which
  **fetches**: it drives to the object, picks it, carries it and places it.
  See [Fetch with TIAGo](#fetch-with-tiago-mobile-manipulation).
- the myAGV Pro with myCobot Pro630 and the F100 gripper, measured through
  a complete Display fetch on all four backends. [F100 setup](myagv-pro.md).

## Run

From the GUI:

1. Choose **Manipulators → franka_panda → asset_franka_panda_panda**, world
   **arm_pick_place_lab**, simulator **PyBullet** or **MuJoCo**, task
   **Display**, and launch. Isaac and Gazebo pass from the command line too
   (`simulator:=isaac` or `simulator:=gazebo`).
2. Open the **Mobile arm** page. Press **Home (direct)** and wait for it to
   settle. The Panda's all-zero start pose is in self-collision, and the
   planner refuses it.
3. In **Pick / place (simulator truth)**, choose `pickup_cube`, choose
   `place_table`, keep the 0.10 m lift and press **Run pick / place**.
4. **Stop task** or **Stop / hold** stops it at any time. The last result
   and its receipt path appear under the buttons.

From the command line, with a launch and a checker the script owns:

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash && source scripts/ssd_env.sh
python3 scripts/run_with_launch.py --log run.log --launch \
  "robot_model:=asset_franka_panda_panda simulator:=pybullet mode:=display map_name:=arm_pick_place_lab" \
  -- python3 scripts/arm_pick_place_check.py --object pickup_cube --support place_table
```

## Pick the cube with the workcell camera

Select the URDF arm and hand variant of Franka Panda, **MuJoCo** or **PyBullet**,
**Display**, and the **Cube** variant of the fixed-arm pick-and-place lab.
Enable experimental robot workflows if the robot selector requires it.
After Launch, select `pickup_cube` and `place_table` in the arm panel,
choose **RGB-D camera** as the pose source, and request pick and place.

The overhead workcell camera publishes synchronized colour, depth and
calibration. The executor checks three fresh estimates against each other
before it plans the grasp. It uses physical object feedback to judge lift
and release. The fixture recognizes the authored red 40 mm cube.
The normal GUI run on 2026-11-22 took 26.52 seconds, measured a 1.1 mm
camera position error, lifted the cube 96.2 mm and left it stable on the
destination table. PyBullet uses the same optical pose and mirrors the
measured objects from its physics client. The normal GUI run on November
28 had 0.8 mm camera position error, raised the cube 99.7 mm and completed
supported release in 39.74 seconds.
[MuJoCo GUI receipt](../status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-workcell-rgbd-2026-11-22.json) · [PyBullet GUI receipt](../status/evidence/r57-urdf-arm-pick-place-2026-11-17/pybullet-gui-workcell-rgbd-2026-11-28.json).

To repeat camera-guided grasps from random poses, start a fixed arm in
**Display** on **arm_pick_place_lab** and run this in a second terminal:

```bash
python3 scripts/arm_camera_pick_place_repeat.py --robot asset_robotiq_fer --seed 1
```

The camera sees the pickup table only. So the arm grasps from the camera's
estimate there, and brings the cube back using simulator truth. The arm goes
Home after each move, so that it does not block the view. [14 of 20 rounds](../status/evidence/r57-camera-arms-2026-12-26/README.md)
with the 2F-85, UMI, 2F-140, YuMi and Panda passed on the four simulators. After
[repairs](../status/evidence/r57-arm-repairs-2026-12-31/README.md) and a
[better heading estimate](../status/evidence/r57-camera-heading-2026-12-31/README.md)
19 of 20 pass; the 2F-140 on PyBullet missed one of 20 moves again. On Isaac the
camera can still misjudge the turn of the small cube by up to 6°. The closing
gripper has corrected that so far.

To plan every move from the camera, choose the map variant **Cube, camera over
both tables** (`arm_pick_place_two_view`) and add `--camera-both-ways`.
[8 of 12 rounds](../status/evidence/r57-place-camera-2026-12-26/README.md) passed at
first. The Panda failed on all four simulators; with its planner
[corrected](../status/evidence/r57-arm-repairs-2026-12-31/README.md) it passes on all four.

**Return Home.** Tick **Return Home afterwards** in the arm panel, or add
`"return_home": true` to the request, to send a fixed arm Home around the object
it has just placed. The task fails if the object moves more than 5 mm. The Home
button takes the straight joint path and does not know about the object.

To add a stationary camera to another fixed-arm workcell, set
`workcell_rgbd_pose` on the map entry in `sim_maps.yaml`. Give the camera's
world XYZ position in metres and WXYZ orientation of its ROS optical frame.
Add `rgbd_targets.yaml` alongside `worlds/` in the map directory with the
object identity, collision dimensions and measured HSV range. Keep the
object visible from the arm's start pose. Isaac uses a USD camera at
the world root. Gazebo Fortress stages a static RGB-D sensor and bridges
its images and calibration to the shared camera topics. In the stepped
workcells the staged Gazebo visual uses the same red finish as the
other backends. Collision geometry stays unchanged.

## Pick a stepped part

Choose the URDF Franka Panda, **Display** and **Fixed-arm pick-and-place
lab → Stepped part**. Select `pickup_stepped` as the object and
`place_table` as the destination. Choose **RGB-D camera** in MuJoCo or
PyBullet to plan from the overhead camera, or **Simulator truth** for
the original pose source. The planner pinches the cylindrical post and
checks the attached post and box foot during the entire move. At release
it checks the footprint and bottom height of the complete part against
the table. A circular grasp surface permits any settled heading. The
executor checks uprightness and rotation over the same settling interval.
One normal MuJoCo GUI run lifted the stepped part 99.5 mm, transferred it,
and confirmed supported release in 31.63 s.
[Measured trial](../status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-place-2026-11-28.json).

For another reviewed rigid payload, author one loose SDF model with a
single link and named box, sphere or cylinder collision elements. In the
arm's `pick_place.compound_payloads` configuration, map the exact SDF
model name to its unique box or cylinder grasp collider. The binding
sets the pinch geometry. Placement and collision checks still use all
colliders.

Besides the Panda, the profiles `asset_robotiq_fer`, `asset_umi_fer`,
`asset_robotiq140_fer` and `asset_yumi` accept the four parts of these maps:
`arm_pick_place_compound`, `arm_pick_place_compound_mesh`,
`arm_pick_place_compound_arch` and `arm_pick_place_offset`. This is
experimental: [27 of 32 rounds](../status/evidence/r57-compound-arms-2026-12-26/README.md)
of ten moves passed. The 2F-140 lost arches on MuJoCo and PyBullet and off-centre
parts on PyBullet, the YuMi lost both on Isaac. In the repeat on PyBullet the
2F-140 placed the off-centre part 10 of 10 times and the arch 9 of 10. The YuMi
placed both parts 10 of 10 times in its repeat on Isaac. The 2F-140
placed the arch 10 of 10 times in its repeat on MuJoCo.

The camera variant uses the single red body rendered by these two
backends. A round lid reveals the center of the post but gives no
heading. The exposed rectangular foot provides a second center and an
orientation modulo 180 degrees. The camera checks both widths, rejects
a center mismatch over 3 mm and uses the source offsets to locate the
model origin. It checks three frames before planning. Simulator poses
remain available to judge the result.

The December 17 camera runs completed supported placement in 32.98 s
on MuJoCo and 40.36 s on PyBullet.
[Measured poses and reproduction](../status/evidence/r57-stepped-rgbd-2026-12-17/README.md).

To configure another two-part target, use the cylindrical post dimensions
in `rgbd_targets.yaml` and name the box or mesh collider in
`foot_collision`. The two colliders must be centered on the model Z axis
and aligned to the model frame. Keep the two foot dimensions distinct
and make sure the rim is visible from above. A mesh needs a flat top with
a centered outline that repeats after half a turn. The estimator compares
the measured rim against the mesh edges and corners. A hidden notch
underneath the part cannot be inferred from this image.

For a MuJoCo workcell, the same payload can combine a convex OBJ or STL
collision mesh with the named box or cylinder pinch surface. Give the SDF
body a positive mass and a diagonal inertia in the model frame. Use a
relative mesh URI and scale, and express collider poses in the normal SDF
link frame. The MJCF converter keeps the mesh and the pinch surface on
one free body. The planner uses their full extent for collision checks and
supported placement. A concave OBJ/STL collider on a loose body is split
into convex parts by `gen_mjcf_worlds.py` (CoACD, stored beside the world;
`bash scripts/install_geometry_dependencies.sh` installs it). MuJoCo would
otherwise collide the mesh's convex hull. The **Stepped part (mesh foot)**
(`arm_pick_place_compound_mesh`, convex) and **Stepped part (arch foot)**
(`arm_pick_place_compound_arch`, concave) world variants each passed the
normal GUI pick and place 3/3 on MuJoCo, PyBullet and Isaac and at least once each
on Gazebo Fortress. In **Display**, choose the URDF Panda and either
variant. Press **Home**, select `pickup_stepped_mesh` or `pickup_stepped_arch`
and `place_table`, then press **Run pick / place**. Check the final pose
after retreat. The [original runs](../status/evidence/r57-mesh-payload-2026-12-07/README.md)
used simulator poses. To plan the grasp from the image, select **RGB-D
camera** under **Object pose** before starting. See the [camera trials](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md)
for lift and final placement measurements on all four simulators.
In Gazebo Fortress the mesh foot appears white. The detector finds the
colored post first, then checks the connected rim against the known
geometry. Successful placement means the part rests upright within the
table bounds. The measured octagon was 32 mm from the target center.

## Diagnose a camera rejection

Watch the Mobile arm panel during the look phase. It shows the last
rejection and the number of consecutive accepted frames. The camera must
see one complete target with valid depth. The lab checks the dimensions
against the world before moving the arm. If the selected object lacks
a camera profile, choose one of the listed targets or explicitly select
**Simulator truth**.

If a fit times out, open the JSON receipt shown below the task. When
a synchronized sample reached the estimator, `plan.look_sample` points
to the rejected RGB, depth, camera calibration, transform and binding.
Use that file to repeat the estimate offline. This command sends no
motion commands.

```bash
python3 scripts/replay_pick_place_rgbd.py "$sample"
python3 scripts/replay_pick_place_rgbd.py "$sample" --simulator isaac \
  --targets src/robot_lab_maps/maps/mobile_fetch_lab/rgbd_boxes.yaml
```

The second command is for TIAGo's block. It substitutes only the color
settings. If there is no sample, check the image topics, timestamps and
optical frame before changing the color range.

For the Gazebo octagon, replay the saved sample with its own map instead.

```bash
python3 scripts/replay_pick_place_rgbd.py "$sample" --simulator gazebo \
  --targets src/robot_lab_maps/maps/arm_pick_place_compound_mesh/rgbd_targets.yaml
```

This applies the current foot mask and converts the principal point of
older Fortress captures to pixel centers. Already corrected captures
keep their original calibration.

## What it does

`urdf_pick_place.py` plans with `robot_lab_mujoco/arm_pick_place.py`, using a
private MuJoCo model of the arm and the world's static collision primitives.
Nothing in the plan touches the plant. It executes through the articulation
contract, in these stages:

1. open
2. above the object
3. straight down
4. close
5. lift
6. over the support
7. straight down
8. release
9. retreat

The planner transforms each reported world model pose through the declared
SDF link and collision poses. It uses the physical collision centre and axes
for grasp, carried clearance and release checks. Configured camera estimates
already use that centre. The support selector uses level collision boxes.
During the lift, only the source surface supporting the object is exempt
from payload collision checks. Other tables remain obstacles.
The private arm scene checks large walls, sloped collision boxes, cylinders,
spheres and multi-part tables. For each model, the support selector uses
the highest eligible level box. The private model welds the robot base to
its measured pose. Wide level floor boxes remain obstacles for moving
links and the payload. Frozen chassis contact with the floor is allowed.
Each supported static collision mesh contributes its convex hull in the
authored pose and scale. Author separate collision parts for passages or
recesses that need to remain open. A missing mesh or a mesh without a
volume blocks the task with a diagnostic. Heightfield and dynamic compound
payload planning remain open.
[MuJoCo mesh geometry](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-mesh).

The carried payload is a mocap body in the planning model. The planner
queries its distance to each static obstacle because the ordinary contact
search skips pairs of bodies without dynamic degrees of freedom.
[MuJoCo collision detection](https://mujoco.readthedocs.io/en/latest/computation.html#collision-detection).
Isaac's loose-body importer keeps the model frame as the rigid body and
places offset box or cylinder colliders beneath it. It publishes the model
pose on `/simulation/free_bodies`. The Isaac Sim 6.0.1 stage check covered
collider transforms, mass and friction material bindings. Physical
pick-and-place with offset objects across backends remains to be measured.
Mobile fetch checks its direct approach, docking and retreat against the
top-down footprints of authored static boxes, spheres and cylinders. These
checks include walls and posts that are unavailable as drop supports. Nav2
owns the longer transit and uses its own costmaps. Direct legs also check
the conservative top-down bounds of the mesh hulls. Terrain clearance
remains pending.

**Checks.** Each stage must pass before the next one starts:

- **Grasp:** the fingers stop on the object.
- **Lift:** the object rises with the tool and holds for a second.
- **Place:** the object rests on the support.

**Receipts.** Each task writes one to `$ROBOT_LAB_RUNTIME_ROOT/pick-place/`.

**Coupled fingers.** The Panda's second finger is coupled *mechanically*,
like the real one-motor hand. PyBullet uses a gear constraint and MuJoCo a
joint equality. Independent fingers lost the cube. Gazebo ignores `<mimic>`,
so there `robot_lab::CoupledJoints` drives both fingers from one command
(`gazebo_mechanical_coupling: true` in the overlay). Without that setting the
second finger has its own hold controller and can carry the part sideways.

**Parts that swing in the hand.** Gazebo's contacts have no torsional
friction, so a part held beside its centre of mass can swing. The Panda sets
`gazebo_grip_torsion: 0.005` (metres, times the finger force) in the overlay.
The gripper's two fingers must be joined by
`gazebo_mechanical_coupling` or `gazebo_symmetric_grip`. For sliding fingers, add
`gazebo_grip_closes_up: true` if they close towards higher positions. For turning
fingers, such as the Robotiq grippers', name the pads and the closing axis:

```yaml
gazebo_grip_torsion: 0.005
gazebo_grip_pads:
  links: [robotiq_140_left_inner_finger, robotiq_140_right_inner_finger]
  axis: [0, 0, 1]   # closing direction in the first pad's frame
```

One gripper of this kind per robot is supported. On
MuJoCo, `mujoco_firm_pads` does the same job. PyBullet has no torsional friction
either. Name the pads and the same length there:

```yaml
pybullet_grip_pads:
  links: [robotiq_140_left_inner_finger, robotiq_140_right_inner_finger]
  torsion: 0.005
```

**Parts that climb the pads on MuJoCo.** The task closes 45 mrad past contact. If
that asks more torque than a finger motor has, the grip shakes and light parts
move up the pads. A lower finger stiffness avoids it. The Robotiq grippers use it.
With it the 2F-85's parts shift at most 1.3 mm in the hand instead of 14.5 mm. The
2F-140 places all parts, but the arch still slides up to 9 mm in its hand
([results](../status/evidence/r57-robotiq-mujoco-grip-2026-12-31/README.md)):

```yaml
mujoco_soft_grip: {stiffness: 40.0, pad_time_constant: 0.008}   # N m/rad, s
```

It needs `mujoco_firm_pads` and a `grip_aperture` joint. The finger damping stays the same.

**Finely meshed fingers on Isaac.** Isaac keeps at most 64 corners of a convex
collision shape, which can round off a flat pad. `isaac_box_collisions: [link, ...]`
lets the named links collide as the box around their mesh, as
`gazebo_box_collisions` does on Gazebo. The YuMi's fingers use it; its
parts now slide at most 6 mm in the grip instead of 13 mm
([results](../status/evidence/r57-yumi-isaac-2026-12-31/README.md)).

**Fingers that press into the part.** On Gazebo each finger joint may use the
full effort limit of its source URDF. The 2F-140's is 1000 N·m, and its pads
closed 4 mm into the part, so the check found nothing between them. With
`gazebo_contract_effort: true` the coupled finger joints get the effort of the
driving joint in the articulation contract instead (4 N·m there).

**Fingers that spread unevenly.** On PyBullet the coupled finger joints follow
the driving joint softly. `pybullet_gear_erp: 0.9` stiffens them (default 0.1).
That is not enough for the 2F-140: with a part in the hand its pads still lean
outward by up to 4 degrees. More solver iterations (`pybullet_solver_iterations`)
halve the lean but placed fewer boxes and arches, so the arm does not use them.

**Wide parts that turn in the hand.** Pads that hold a part along one edge let it
turn when the hand leans or starts abruptly. Two `pick_place` settings make the
loaded moves gentler, in every simulator:

- `carry_max_tilt_deg`: how far the hand may lean from straight down on the way
  over the support. Joint moves that lean further are replaced by straight ones,
  which can take up to three times as long.
- `carry_ramp_s`: seconds in which lifting, carrying and lowering reach and leave
  full speed.

The 2F-140 uses 5 degrees and 0.5 s. Whether that cures its PyBullet rounds is
[still being measured](../status/evidence/r57-gentle-carry-2027-01-02/README.md).

**Gazebo.** URDF arms without `<ros2_control>` get one JointPositionController
per joint (the display hold, on `/model/<robot>/joint/<joint>/cmd_pos`).
That controller ignores its gain here and jumps to every new reference in one
physics step, which shakes a held part. With `gazebo_smooth_servo: true` in
the overlay the joints use the lab's own servo on the same topics. Only the
Panda, the FER with the 2F-85 or the UMI gripper, and the YuMi set it so far.
`urdf_gazebo_articulation.py` runs the same contract on them, and
`gazebo_free_bodies.py` publishes the object truth. Mount arms above the
floor: the UR10 lying at its zero pose chattered on floor contact.

[Measured runs and limits](../status/evidence/r57-urdf-arm-pick-place-2026-11-17/README.md).

## Pick a cylinder on its side

Choose **Arm pick-and-place lab → Cylinder on its side** in the map selector.
Launch the URDF Franka Panda in **Display**, press **Home (direct)**, then choose
`pickup_can` and `place_table` in **Pick / place**. The planner estimates the
horizontal axis from the measured simulator pose, closes across the diameter
and checks the full projected cylinder against the support. It checks the
measured resting axis and height after release. The scene and private Panda
plans are checked. Direct runs without the GUI pass 3/3 on each of the four
simulators ([receipt](../status/evidence/r57-can-side-2026-12-24/README.md)).

The can has a rolling resistance in the world file. Without one it rolls off
the table after release. For your own lying cylinder, copy both
the `rolling_friction` setting and the Hydrodynamics plugin from this world:
Gazebo ignores the first and needs the second.

## Pick an off-centre part, and repeat moves

Choose **Arm pick-and-place lab → Off-centre part**, then `pickup_offset` and
`place_table` in **Pick / place**. The part's centre of mass is 17 mm beside
the post the hand grips.

To move an object back and forth between the tables, start the Panda in
**Display** on that map and run this in a second terminal:

```bash
python3 scripts/arm_pick_place_repeat.py --object pickup_offset --seed 1 --spread 0.05
```

It draws ten random targets and turns, and checks each resting pose against
simulator truth (10 mm, 5 degrees). Use `--object pickup_cube --spread 0.08` on the
**arm_pick_place_lab** map. Each part passed 10/10 on each of the four
simulators ([receipt](../status/evidence/r57-repeat-offcentre-2026-12-24/README.md)).

## Use a linkage gripper (Robotiq 2F-85 on the FER)

`asset_robotiq_fer` is the FER arm with a 2F-85. Launch it in **Display** on
**arm_pick_place_lab** with experimental profiles enabled, then pick and place
as with the Panda. For repeated moves:

```bash
python3 scripts/arm_pick_place_repeat.py --robot asset_robotiq_fer --object pickup_cube --seed 1 --spread 0.08
```

It passed 10/10 on each of the four simulators
([receipt](../status/evidence/r57-robotiq-pick-place-2026-12-24/README.md)).
The GUI route is available but was not measured.

The wider 2F-140 is `asset_robotiq140_fer`. It takes objects from 10 to 115 mm wide. Its test object
is a 100 mm box on the map **arm_pick_place_wide**:

```bash
python3 scripts/provision_hand_arm.py robotiq140 --download
python3 scripts/arm_pick_place_repeat.py --robot asset_robotiq140_fer --object pickup_box --seed 1 --spread 0.06
```

It places the cube and the box 10 of 10 times on MuJoCo and Isaac. Gazebo
does too since its [grip friction was corrected](../status/evidence/r57-arm-repairs-2026-12-31/README.md).
Do not use PyBullet for the box with this hand: it placed only 6 of 10 in the
[latest round](../status/evidence/r57-pybullet-torsion-2026-12-31/README.md).

To set up another gripper whose pads travel on an arc, copy these overlay
settings from `asset_robotiq_fer`:

- `grip_aperture`: driven joint angle and the gap between the pads.
- `pad_reach`: gap and how far the pads have moved along the tool. Grasps are
  planned at the gap that holds the object.
- `mujoco_joint_armature` and `mujoco_stiff_couplings`: use them when the
  source gives the finger joints no motor inertia. Without them a held cube
  slid up the pads on MuJoCo.

## Use one arm of a two-armed robot (ABB YuMi)

The right arm of `asset_yumi` picks and places; the left arm stays parked.
Both tables are only within its reach when the robot stands off centre, so
set the start position to x 0.07, y 0.12:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_yumi \
    simulator:=pybullet mode:=display map_name:=arm_pick_place_lab \
    spawn_x:=0.07 spawn_y:=0.12 allow_experimental_assets:=true
python3 scripts/arm_pick_place_repeat.py --robot asset_yumi --object pickup_cube --seed 1 --spread 0.08
```

It passed 10/10 on each of the four simulators
([receipt](../status/evidence/r57-yumi-pick-place-2026-12-24/README.md)).
The GUI route was not measured.

Settings to copy for a similar robot:

- `gazebo_box_collisions`: links that collide as the bounding box of their
  mesh. Use it when Gazebo slows down as soon as the fingers touch a part.
- `mujoco_base_contact_exclusions`: arm links that may overlap the fixed body.
  Use it when the body's convex hull encloses the shoulders. List the same
  links under `exclude_base_contacts` in `pick_place`.

## Use two independent slides as one gripper (UMI on the FER)

`asset_umi_fer` has two finger joints without a `<mimic>` between them. Its
profile moves them as a pair:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_umi_fer \
    simulator:=pybullet mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true
python3 scripts/arm_pick_place_repeat.py --robot asset_umi_fer --object pickup_cube --seed 1 --spread 0.08
```

With these settings it passed all 70 moves on the four simulators
([receipt](../status/evidence/r57-umi-pick-place-2026-12-25/README.md)).
On Gazebo the cube slips a few millimetres in the hand during the carry. The
GUI route was not measured.

Settings to copy for a similar gripper:

- `grip_joints`, with `pybullet_symmetric_grip`, `isaac_symmetric_grip` and
  `gazebo_symmetric_grip`: keep the two fingers level.
- `spawn_at_home`: start at Home. Use it when the path from the all-zero pose
  would drive the gripper into the arm.

## Fetch with TIAGo (mobile manipulation)

For a loaded Nav2 crossing, use the [two-room walkthrough](tiago.md#carry-a-block-through-a-doorway).
For a first pickup in one room, follow the steps below.

From the GUI: choose **Mobile manipulators → PAL Robotics TIAGo** (official source variant),
world **mobile_fetch_lab**, simulator **MuJoCo**, **PyBullet** or **Isaac**, task
**Display**, and launch. On the **Mobile arm** page press **Home (direct)**,
then in **Fetch** choose `fetch_block` and `drop_table` and press **Run
fetch**. For the [measured camera runs](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries),
enable experimental profiles and choose **Object pose → RGB-D camera**.
Use Navigation in any of these three simulators or Display in Isaac. Check the final
`clear_arrived` entry for the block pose after withdrawal. The task
fails if the released block shifts 5 mm or more or rotates over 3°.
To repeat the interlock check on Isaac, use `simulator:=isaac` and add
`--warmup 40 --timeout 820` before `--launch` in this command.

```bash
python3 scripts/run_with_launch.py --log run.log --launch \
  "robot_model:=asset_pal_tiago simulator:=mujoco mode:=display map_name:=mobile_fetch_lab" \
  -- python3 scripts/arm_pick_place_check.py --robot asset_pal_tiago \
     --object fetch_block --support drop_table --probe-interlock
```

**Phases.** One request runs five phases:

1. **to_object:** drive to a standoff facing the object's table edge.
2. **pick:** planned on arrival from the measured base pose.
3. **carry:** back off, turn, drive to a standoff at the destination
   table.
4. **place:** planned on arrival.
5. **clear:** back off.

**Driving.** Drives are straight legs on `/cmd_vel`, steered by
`/odom/ground_truth`. A request is refused when a leg would pass too close
to a table: the base radius for straight approaches and back-offs, the
carried-arm radius for the other legs. There is no Nav2 in Display.

**Driving with Nav2 (Nav mode, experimental).** Launch with `mode:=nav
allow_experimental_assets:=true` (in the GUI, tick **Enable experimental
robot workflows** and choose **Nav**). The node then sends the transit legs to Nav2:
to the run-up point before the pickup table, and, while carrying, to the
run-up point before the drop table.

- **Hand-off:** once AMCL puts the base within 0.15 m of the run-up point,
  the node requests cancellation. It waits for the owned action to end and
  the measured base to stop before starting the 0.6 m truth-steered dock.
- **Short legs:** a leg under 0.5 m stays straight.
- **Carry footprint:** after the measured lift, the node sends the base
  circle, projected source collision bounds at measured joints and the
  oriented payload bounds. Both Nav2
  costmaps must publish matching polygons before loaded transit. The loaded
  footprint remains through docking and is cleared after supported release.
  If Stop interrupts the carry, **Run fetch** stays disabled until you start
  a new simulation.
- **Forcing straight legs:** `--transit straight` (request
  `"transit": "straight"`) keeps the straight legs in Nav mode.

[Navigation through withdrawal](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries) · [Earlier transit only](../status/evidence/r59-tiago-nav2-fetch-2026-11-17/README.md).

**Base and arm never move together.**

- The node sends no drive command while the articulation is active, and
  no arm target while the base moves.
- The articulation contract enforces the same: an active arm inhibits
  `/cmd_vel`, and a moving base makes the contract reject arm targets.
- `--probe-interlock` checks both from outside. It sends drive commands
  during arm motion, and an arm target during the carry.

**Carrying.**

- `grip_joints` let the fingers keep squeezing across the Stop that ends
  each arm phase and while the base drives. TIAGo keeps up to 20 mm, its
  16 N grasp force.
- The block must keep its pose relative to the base within 3 cm.
- The receipt has a 2 Hz trace of the base, object and fingers.

**Why a tall block.** PAL's finger pads reach 0.09 m past
`gripper_grasping_frame`. A 40 mm cube on a table cannot be gripped from
above, so the world uses a 40 × 40 × 150 mm, 100 g block. The planner grips
it higher up, so the fingertips clear the table.

### Grasp from the head camera

On the Fetch section, set **Object pose → RGB-D camera** before **Run
fetch** (script: `arm_pick_place_check.py --pose-source rgbd`).

1. After the drive, TIAGo tilts its head to the profile's
   `pick_place.look` pose.
2. Each new RGB-D frame is fitted using the object's declared shape, size
   and OpenCV HSV range. The lab reads `rgbd_targets.yaml` for boxes and
   upright cylinders and still accepts `rgbd_boxes.yaml` for existing worlds.
   Both formats must name a loose object with matching collision dimensions
   and shape in the selected world.
3. Three estimates within 1 cm of each other make the grasp pose.
4. The place uses where the object sat in the hand at the grasp.

Simulator truth still picks the table to drive to and judges the result.
The receipt's `perceived` block records the estimate and its error against
truth. A world without a binding for the object offers only **Simulator
truth**. If no estimate comes within 30 s, the task stops, and the last
camera frame is saved next to the receipt.
[Measured head-camera deliveries](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries).

To exercise the cylinder fit, select **Mobile fetch lab → Upright cylinder
for TIAGo**, choose `fetch_can`, and use the camera pose option. The estimator
uses the observed circular lid and the declared height to recover the body
center. Circular symmetry gives no observable yaw, so the estimate uses a
canonical upright orientation. A clipped or incomplete lid is rejected.
The [cylinder deliveries](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder)
used both Display and Navigation on MuJoCo, PyBullet and Isaac Sim. In **Mobile arm**,
wait until the robot has backed away. The status shows peak translation
and rotation of the released object during withdrawal. An old receipt
without this measurement shows **unverified**.

For loaded Navigation, the GUI qualifier and the CLI with
`--transit nav2` require both costmaps to confirm the payload before
the Nav2 action, followed by a measured arrival at the table.
`loaded_nav2_outcome` records `arrived` for a completed action and
`handoff` when the fetch canceled its action near the table for direct
docking. A short drive without an action can still deliver the object,
but it cannot qualify a loaded Nav2 route.

If the arm stops before descending, check the approach stage for
`pregrasp_shift_m`. A 10 mm change in object position cancels the grasp.
For a timed-out stage, compare `planned`, `target`, `reference` and
`measured` in its `joints` record. A different target can mean that
the command was rejected. Check `controller_status` before adjusting
the path. If the reference has reached the target but the measured
position stays behind, inspect the joint motion and nearby contacts.

## Add another arm

Give the arm's installed profile these blocks (TIAGo's in
`installed_overlays.yaml` is the mobile example; add `mobile` and
`grip_joints` for a mobile base):

- an `articulation` block (`panel: arm`, position channels);
- a `pick_place` block:
  - `arm_joints`, `finger_joints`;
  - `tool_body`: the MuJoCo body after fixed links merge;
  - `tcp_offset`, `tool_yaw_offset`;
  - `finger_open`, `finger_closed`, `max_object_width`.

Couple fingers that share one motor with `mechanical: true`. The world needs
loose objects as single-link primitive models with
`<static>false</static>` and a mass.
