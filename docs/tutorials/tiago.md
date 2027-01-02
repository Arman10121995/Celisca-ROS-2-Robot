# PAL Robotics TIAGo

The normal installed robot selector includes **PAL Robotics TIAGo**, profile
`asset_pal_tiago`. This is the complete official ROS 2 Humble PMB2 assembly:
differential base, torso lift, seven-joint arm, two independent parallel
fingers and pan/tilt head. Five pinned official PAL repositories supply the
description and dependencies; all five root licenses are Apache-2.0.
The [official public source manifest](https://github.com/pal-robotics/tiago_tutorials/blob/humble-devel/tiago_public.repos)
and [pinned TIAGo description](https://github.com/pal-robotics/tiago_robot/tree/f1c33c92bdde7c1dd79f0c3e739e98a233dbd30b)
explain the upstream package structure.

## Run from the GUI

1. Select **Mobile manipulators**, **PAL Robotics TIAGo**, its official
   PMB2/arm/gripper variant, **MuJoCo**, **Display** and `nav_empty`.
2. Run the automatically filled command. Let the base settle.
3. Use **Drive** for base motion and Stop. Use **Mobile arm** for all twelve
   position channels, including the torso, fingers and head.
4. Copy measured values before jogging. Enter or drag a target, then explicitly
   press Apply or −/+. Editing alone sends nothing. Finger values are metres;
   torso values are metres; arm/head values are radians.
5. Stop / hold, leaving the control page, changing selection or losing the
   operator heartbeat holds measured positions. Base motion inhibits joint
   commands, and moving joints inhibit Drive.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source scripts/ssd_env.sh
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_pal_tiago simulator:=mujoco \
  mode:=display map_name:=nav_empty
```

PyBullet and Isaac have portable adapter entries too. Their individual
measurements and limitations are in the [receipt](../status/evidence/tiago-2026-11-14/README.md).
Display is the currently exposed workflow. The sensor topics alone do not
qualify SLAM, localization, Nav2 or object tasks. MuJoCo also offers the joint
planning workflow below; other-backend planning remains under R5.9.
Gazebo is unavailable for this variant: the official
modern Gazebo controller plugin needs a separate Fortress port.

In Isaac, applying either finger target moves the two jaws together.
The lab uses a compliant PhysX constraint to keep both reported openings
aligned during closure. Each original source motor retains its 16 N cap.
Measured jaw separation over the coupling tolerance inhibits Drive. The
constraint and command contract are checked on Isaac Sim 6.0.1. The physical
Isaac fetch remains experimental. [NVIDIA articulation guide](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/110.0/dev_guide/rigid_bodies_articulations/articulations.html#articulation-mimic-joint-compliance).

## Plan joint targets in MuJoCo

**Mobile arm → Plan targets / Plan Home → Execute plan** is available for
this source in MuJoCo Display. It plans joint configurations, not a Cartesian
tool pose, grasp or object transfer.

1. Wait for startup settling and **Base Drive available**. The Plan buttons
   stay disabled while the articulation moves.
2. Press **Use measured**, then edit the joints you want to change. Alternatively,
   **Plan Home** fills the official Home endpoint plus the declared finger/head
   targets and requests a plan. Neither planning button moves the robot.
3. Inspect the targets and planner feedback. A direct valid route is used
   first; otherwise the existing bounded RRT-Connect searches configurations.
   The page shows the algorithm, waypoint count and progress.
4. Press **Execute plan** within ten seconds. It sends the planned waypoints
   to the same original finite-force servos. Planned rates are lower than the
   manual caps, based on source rates and servo lag, so the tracking guard
   remains strict. Every waypoint must settle for 0.2 simulated seconds.
5. **Stop / hold** revokes the route and holds measured joints. Leaving the
   page, changing selection or losing the heartbeat also stops execution.
   A direct Apply/Jog/Home during a pending/active plan first stops the entire
   route; observe the new state and retry the direct command.

Planning clones the compiled model/data. It never writes the live robot or
object pose. Its frozen scene includes the world geometry, other joints,
mocap actors, equalities and the measured robot start. Plan/source/plant
identities and scene/snapshot digests are reported on the existing articulation
state topic. A changed model, moved base/held joint/world/actor, expired plan
or lost operator lease requires a new plan.

Collision edges follow the controller's **independent joint-rate clipping**,
including joints that finish early. Samples are at most 25 ms apart, with
angular increments at most 0.005 rad and linear increments at most 1 mm.
The search is bounded to eight seconds, 12,000 collision inspections and 64
execution waypoints. During execution the measured configuration and next
servo reference are checked against the compiled collision geometry. New or
worsening penetration, tracking divergence or a settling deadline holds the
robot. Existing resting contacts and declared importer exclusions remain;
this is sampled collision checking, not continuous-collision certification.

Flex collision worlds currently disable this planner. Moving actors can
invalidate a frozen plan; predictive moving-obstacle arm planning is not
implemented. PyBullet and Isaac keep their direct joint controls and show
planning as unavailable. A failed plan never falls back to direct motion.

One normal GUI TIAGo/MuJoCo/`nav_empty` Plan → Execute reaches head, torso,
arm joint 4 and both fingers. Another run completes that motion, then
interrupts a second route with the GUI Stop button. The source-collision
detour has a separate physical fixture and dense audit; it is not a TIAGo
obstacle mission. [Planning receipt](../status/evidence/tiago-joint-planning-2026-11-14/README.md).

## Move the tool by XYZ in MuJoCo

On **Launch → Mobile arm**, use **Tool pose in robot base**. The pose shown
is the measured PAL grasp frame. Positive X is forward, Y left and Z up
relative to the base.

1. Start in `nav_empty`, let the robot settle, and select **Use measured tool pose**.
2. Click **+** on Z to add 0.02 m, or edit the XYZ fields in metres. These
   edits do not move the robot. Start with small offsets from the measured pose.
3. Choose **Keep final angle**, **Set roll / pitch / yaw** in degrees, or
   **Position only** to give the solver more freedom.
4. Click **Plan pose**. If the plan is ready and the target looks right, click
   **Execute plan** within ten seconds. **Stop / hold** interrupts the route.

The requested orientation applies to the endpoint. The arm may curve or
rotate along the route, and its head and fingers are held. If no valid
solution is found, use a smaller offset, move the base, or try position-only.
The planner refuses requests over 0.35 m from the measured tool. It uses the
same rigid-scene and source-servo guards as joint planning. The GUI reports
the measured final error; a [20 mm reach in `nav_empty`](../status/evidence/tiago-cartesian-2026-11-20/README.md)
settled within 0.15 mm. Use the separate Fetch panel for grasping objects.

## Fetch an object (MuJoCo, PyBullet, Isaac Sim)

In world `mobile_fetch_lab`, the **Mobile arm** page's **Fetch** section
makes TIAGo do the whole task. It drives to `pickup_table`, picks
`fetch_block`, carries it to `drop_table` and places it. Base and arm never
move together. Enable experimental profiles and select Navigation in
MuJoCo, PyBullet or Isaac Sim. Isaac Display also completed the task. Wait for **Home (direct)**
to finish and select **Object pose → RGB-D camera** before pressing
**Run fetch**. Compare your run with the [measured deliveries](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries).
The [first Isaac runs](../status/evidence/v6-tiago-park-2026-12-17/README.md)
tipped the block while backing up. The controller now raises the open
fingers by at least 0.15 m before reversing and checks the released
object until the chassis stops. The
[pick-and-place tutorial](urdf-arm-pick-place.md#fetch-with-tiago-mobile-manipulation)
covers the run, the checks and the limits.

To compare shapes, change the map to `mobile_fetch_lab_can`,
select `fetch_can` and `drop_table`, then use **RGB-D camera** again.
Use Display for a direct drive or Navigation for a Nav2 transit.
During carry, **Fetch** shows the measured lift and how far the can
has moved relative to the chassis. After docking, compare this with
the movement on the table while the robot backs away.
If the arm cancels its descent, check how far the can moved during
approach. A displacement of 10 mm invalidates the camera estimate.
Reset the scene before trying again with a tipped can.
[Upright cylinder measurements](../status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder).

In Navigation mode, both costmaps must confirm the footprint of the
loaded robot. **Handed off** means the fetch requested cancellation near
the table, waited for Nav2 to release control and stopped the base before
direct docking. **Goal reached** means Nav2 finished the transit itself.
Short legs can stay on direct drive. In that case the panel reports
**No confirmed loaded Nav2 leg** even when placement succeeds. On Stop,
the panel stays in **stopping** until the previous action ends, including
when its acceptance arrives after Stop.

## Carry a block through a doorway

1. Enable experimental assets and select **PAL Robotics TIAGo**, **Navigation**
   and `mobile_fetch_lab_rooms`. Choose PyBullet, Isaac or MuJoCo.
2. Launch, open **Mobile arm**, then press **Home (direct)**. In **Fetch**,
   select `fetch_block`, `drop_table` and **RGB-D camera**, then **Run fetch**.
3. Watch the loaded outline in RViz. The arm projects farther on one side,
   so the base should cross slightly off centre. Both costmaps must confirm
   the loaded outline before each doorway action.
4. Watch for both the entry goal and the straight crossing to succeed. The
   final approach can hand off to direct docking. Check that the gripper
   releases the block and the robot backs away without dragging it.

The [room records](../status/evidence/r59-loaded-passage-2026-12-29/README.md)
include a full delivery on each of these simulators. MuJoCo repeats have
also stopped on collision warnings and placement checks. If a loaded run
stops, restart the simulation before another fetch. The head camera finds
the grasp. Table and docking poses still use simulator data.

## What stays original, and what the lab supplies

| Part | Contract |
|---|---|
| Source mechanics | Original link/joint transforms, axes, collision geometry, URDF inertials, public-simulation fixed casters and their low friction |
| Base | Original 0.0985 m wheel radius, 0.4044 m separation and 6 Nm limit; lab caps 0.2 m/s and 0.4 rad/s |
| Arm / head / fingers / torso | Original position ranges and effort limits; lower lab joint rates, bounded position PD and plant gravity support; opt-in native PhysX generalized compensation on Isaac |
| Fingers | Independent source joints in URDF, with synchronized jaw openings in the PyBullet and Isaac simulation adapters |
| Home | Official motion's final arm/torso endpoint, head zero and lab 0.04 m finger opening; explicit operator command |
| LiDAR | Declared panoramic lab scan at `base_laser_link`, not the source SICK field of view |
| RGB-D | Source head camera mount and horizontal field of view; lab 320 × 240 / 5 Hz, 0.3–8 m clipping |
| IMU | Ideal simulated root observer, explicitly labelled `base_footprint` |
| Not exposed | Source sonars, wrist force/torque sensor and physical robot drivers |

**Home (direct)** sends an endpoint target without checking a route.
**Plan Home** checks a joint route to that endpoint; it does not replay the
vendor's complete timed motion. Manual joint controls do not provide obstacle
avoidance. R5.9 must add Cartesian/task planning, grasp/custody and payload
footprints before autonomous manipulation/transport is advertised.

The source description totals **84.66799184112 kg**; this is a model sum,
not a claim about hardware weight. Its two antenna inertia tensors are
indefinite and two tool frames have zero tensors. The source URDF is retained,
but existing backend importers regularize these and may bound tiny inertias.
MuJoCo compiled 84.668099800 kg and excluded three overlapping rest-pose
contact pairs. These are declared import approximations. Do not call this
calibrated or identical dynamics. Source joint friction/damping and
the original 6 N·m effort envelope remain intact. Until December 26 the MuJoCo
wheel servo gain (10) was too low for the 2 N·m of dry friction in each wheel:
0.12 m/s reached about 0.079 m/s, and a 0.1 rad/s turn about 0.03 rad/s. With
gain 100, 0.1 m/s reaches 0.097 m/s and 0.1 rad/s reaches 0.076 rad/s. The
effort limit still caps a turn on the spot at about 0.22 rad/s. With this gain
TIAGo passed [3 of 3 `nav_obstacle` missions](../status/evidence/v13-failing-cells-2026-12-26/README.md#tiago-on-mujoco-with-the-corrected-wheel-gain-december-27)
on MuJoCo. On Isaac it reaches the goals but turns too slowly to finish them
(0 of 3), and it drives at about half the commanded speed. The cause is
[not known yet](../status/evidence/r36-isaac-drive-hold-2026-12-26/README.md#result).

The Isaac TIAGo profile enables `isaac_park_wheels`. When both wheel
commands are zero and both measured speeds fall below 0.05 rad/s, the
controller records the wheel angles. It counters subsequent encoder
drift with a correction capped at 0.04 rad/s through the existing wheel
drives. A turn or forward command releases both wheels. A reset or lost
articulation command stream clears the recorded angles. The profile uses
32 position and 8 velocity iterations for this PhysX articulation.
The lab increases wrist stiffness eightfold so the loaded wrist can
settle within 0.010 rad. Each finger uses half stiffness to avoid
squeezing the block sideways. Damping scales with the square root of
each stiffness ratio. The effort limits stay unchanged.
The [Isaac trials](../status/evidence/v6-tiago-park-2026-12-17/README.md)
record the parked base, drive, grasp and lift measurements separately.

Isaac explicitly binds the source scalar link-friction values to original
colliders, including fixed caster frames and instanced collision meshes.
The adapter uses minimum friction combination so the 0.01 caster friction
can remain low against an ordinary floor; a separately authored floor with
maximum combination can override this and needs its own contact check. This
is a declared scalar contact port, not Gazebo solver equivalence.

The wheel-joint port also preserves the source **2 Nm** Coulomb friction and
**1 Nm/(rad/s)** damping using native axis friction efforts. The importer had
treated the URDF friction number as a dimensionless bearing coefficient.
Static/dynamic effort are both set to the source's single friction value;
viscous damping converts to the SDK's angular degree units. The original
6 Nm motor envelope remains unchanged. See the
[native axis friction units](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/110.1/dev_guide/joints/physx_joint_schema.html).

Isaac's previous fixed-slide gravity estimate cannot support the horizontal
arm. This profile explicitly opts into native PhysX actual-pose generalized
gravity compensation each physics step. Feedforward replaces the old slide
estimate and reserves its force from the same original effort envelope; it
does not add an unlimited force. Missing/non-finite native feedback stops the
SDK control path. Other robot profiles retain their existing default. The
failed startup-interlock and slide-only-gravity trials are retained in the
receipt.

The native tensor's floating-base layout starts with six root-wrench entries,
then joint forces. The adapter handles that layout explicitly; the host's
deprecated wrapper truncates/indexes it as a joint-only vector. Fixed and
floating layouts have separate checks. See the
[PhysX gravity-compensation contract](https://nvidia-omniverse.github.io/PhysX/physx/latest/_api_build/classPxArticulationReducedCoordinate.html).

The camera rides the moving head: MuJoCo attaches it to the nearest retained
URDF ancestor, while Isaac selects only rigid ancestors after fixed-link
fusion. Missing movable carriers disable/fail the camera path instead of
pretending a fixed base camera matches moving-head TF.

## Provision or extend the source adapter

```bash
source scripts/ssd_env.sh
python3 scripts/provision_tiago.py --download
```

This downloads immutable pins to SSD, expands Xacro through a private
source-backed ament prefix, validates all fourteen command interfaces and
twelve position envelopes, resolves and hashes every mesh, copies license
notices and incrementally registers one complete robot. It does not install
vendor hardware drivers or modify their checkouts. Re-running preserves other
robots and worlds. The separate `integration.json` records the exact source
pins, resource hashes, source Home endpoint, degenerate inertials and lab
adapters.

Entry points are `scripts/provision_tiago.py`,
`robot_lab_utils/tiago_source.py`, the existing `urdf_articulation` controller
and GUI `urdf_arm_controls.py`. Follow the contributor course for new robot
and map adapters; keep any future Fortress or manipulation variant's support
and evidence separate from this Display profile.

The joint planner lives in `robot_lab_mujoco/articulation_planner.py` and reuses
`bounded_control_planner.connect_controls`. Its source profile explicitly
opts into `robot_lab.articulation_plan.v1` on MuJoCo. The ROS bridge queues
planning requests into the physics step, then the worker owns a cloned model
and data. Keep original source rates as ceilings; the executor's lower
`position_rates` must match the collision sampler. An internal planning hold
preserves the current authorized lease; operator Stop still rotates the plant
generation and revokes that lease. Do not replace either with live pose writes.

For the next R5.9 step, add Cartesian/TCP IK on the same private source model
and route its joint candidates through this planner. Hold unrelated head/
finger/base coordinates, preserve source bounds and scene binding, then add
real grasp/custody and payload-footprint contracts. A collision-free joint
route does not establish a grasp or authorize navigation with a payload.

### Experimental laser docking in the two-room lab

For a separate MuJoCo experiment, run the launcher from a shell with
`ROBOT_LAB_TIAGO_TABLE_LASER=1` set for that process only. Choose
`asset_pal_tiago`, Navigation and `mobile_fetch_lab_rooms`. Request
`fetch_block` to `drop_table` using the head RGB-D camera and Nav2 transit.
The flag is specific to this combination. Leave it unset for normal launches.

The starting block location comes from the world file. The base follows
map TF on approach, acquires the complete near edge of the selected table
and steers toward it without sideways velocity. The node refits the edge
at rest for camera projection and arm planning. It checks the laser fit
against simulator pose and stops on stale data or excessive disagreement.
The planned base height is zero on this flat floor. Simulator observations
still provide interlocks, support checks and scoring. This experiment is
not a hardware workflow. Check the pick and place edge fits, both laser
back-offs, loaded crossing and final withdrawal in the result.

For a worked example, see the [recorded scan analysis](../status/evidence/r59-loaded-passage-2026-12-29/README.md#tiago-edge-fits-from-recorded-scans).
It shows how to compare the estimated base pose with a synchronized
ground-truth sample after the run. The first live laser attempt stalled
at Nav2 startup before it reached either table.
