# Camera-guided manipulation on December 18–19, 2026

These are individual experimental runs through the Robot Lab GUI on the
Jetson. The Panda profile is `asset_franka_panda_panda` in Display.
The sensor is a fixed 320 × 240 RGB-D camera facing straight down.
The estimator fits a cylindrical post lid and compares the lower rim with
the upper outline of the declared mesh. This measures heading modulo 180°.
It cannot tell whether there is a notch under the part. The selected
world supplies the part identity and collision geometry.

## Panda measurements

| Backend and fixture | Task | Frames used | Lift | Hold drift | Final position in metres |
|---|---:|---:|---:|---:|---|
| [MuJoCo octagon](mesh-mujoco.json) | 32.31 s | 3 | 99.5 mm | 0.2 mm | 0.4990, 0.2470, 0.3219 |
| [Isaac Sim 6.0.1 octagon](mesh-isaac.json) | 40.88 s | 3 | 98.3 mm | 0.1 mm | 0.5002, 0.2489, 0.3220 |
| [MuJoCo arch](arch-mujoco.json) | 34.21 s | 3 | 99.5 mm | 1.9 mm | 0.4992, 0.2459, 0.3219 |
| [PyBullet octagon](mesh-pybullet.json) | 40.00 s | 3 | 99.8 mm | 0.2 mm | 0.5002, 0.2502, 0.3230 |
| [PyBullet arch](arch-pybullet.json) | 40.03 s | 3 | 99.7 mm | 0.2 mm | 0.5001, 0.2525, 0.3230 |
| [Isaac Sim 6.0.1 arch](arch-isaac.json) | 33.74 s | 4 | 98.5 mm | 0 mm | 0.4985, 0.2490, 0.3220 |
| [Gazebo Fortress arch](arch-gazebo.json) | 29.74 s | 3 | 87.0 mm | 1.4 mm | 0.5154, 0.2377, 0.3220 |
| [Gazebo Fortress octagon](mesh-gazebo3.json) | 33.81 s | 14 | 82.4 mm | 0.2 mm | 0.5151, 0.2214, 0.3220 |
| [Gazebo Fortress arch, corrected camera](arch-gazebo2.json) | 31.29 s | 4 | 95.9 mm | 0.1 mm | 0.5003, 0.2384, 0.3220 |

All placements listed here ended upright and stationary inside the support after
the arm withdrew. PyBullet estimated the position within 0.9 mm for both parts.
The first two estimates agreed with the independently reported
model origin within the 0.1 mm reporting resolution at the default spawn.
The estimator's position bounds were much larger at 8.8 and 9.7 mm.
The first two reports predate the change to the top-level pose label.
Their `perceived.pose_reference` correctly identifies the compound origin.

## Fortress mesh observations

The [first octagon trial](mesh-gazebo.json) rejected 114 frames. Fortress
drew the OBJ foot in white, so a red-only mask could see the post but
no rim. The Fortress setting now requires a unique colored post and
includes only connected bright neutral pixels. The depth, rim support
and known dimensions still have to agree. The [next trial](mesh-gazebo2.json)
estimated the center within 1.8 mm but exceeded the lift drift limit
at 11.2 mm. The first arch run used the same calibration and completed.

The reported optical axis at (160, 120) is half a pixel away from
the [rendered center](../r72-perception-benchmark-2026-10-13/depth-node)
of (159.5, 119.5). At 563 mm depth and a 221.765 pixel focal length
that difference is 1.27 mm per axis. The workcell now converts the
reported corner convention once. Other renderers, custom principal
points and the TIAGo head camera are unaffected. The corrected
[octagon run](mesh-gazebo3.json) reported zero position error at 0.1 mm
resolution. The part moved relative to the jaws while traveling and
settled 32 mm off center. This measured a supported placement only.
The 0.2 mm drift refers to the one-second hold after lift.

## TIAGo head camera

The [first Isaac run](tiago-camera.json) docked and rejected all 34 frames
before the 30 s look timeout. No grasp was attempted. The saved frame
showed the block's brightly lit lid near OpenCV HSV (8, 55, 245). The
original minimum saturation was 150. The Isaac binding now uses a 3 × 3
RGB median filter and a minimum saturation of 40. It keeps the original
metric depth, object dimensions and geometric acceptance checks.
Isaac stopped gracefully and the launch exited with code zero even
though the task failed.

The [next attempt](tiago-camera2.json) accepted three estimates and
located the block within 1.1 mm. The arm was still approaching its
target when the wall timer expired. Joint three was 0.0152 rad from
target. The controller now uses the simulation clock for the 30 s
motion deadline and retains a 120 s wall backstop. The original 0.010 rad
settling criterion remains in effect.

## TIAGo deliveries

These runs used the GUI with `asset_pal_tiago`, `mobile_fetch_lab`,
`fetch_block` and `drop_table`. The grasp used three agreeing RGB-D
observations. The known map and simulator poses still supplied the
supports, final docking and independent outcome checks. The new
150 mm open-gripper retreat kept the fingers above the block. The
checker tracked displacement and rotation until the chassis stopped.
Values are rounded to the resolution of the stage records.

| Backend and mode | Task | Position error | Lift | Peak shift during withdrawal | Peak rotation |
|---|---:|---:|---:|---:|---:|
| [MuJoCo Navigation](nav-mujoco.json) | 162.64 s | 2.3 mm | 99.0 mm | 0 mm | 0 rad |
| [PyBullet Navigation](nav-pybullet.json) | 163.14 s | 3.7 mm | 99.9 mm | 0.01 mm | 0.00008 rad |
| [Isaac Display](tiago-camera3.json) | 209.02 s | 3.2 mm | 98.2 mm | 0 mm | 0.00004 rad |
| [Isaac Navigation](nav-isaac.json) | 241.56 s | 1.4 mm | 99.2 mm | 0 mm | 0 rad |

All three navigation trials recorded the loaded outline on the global and
local costmaps. The controller canceled its Nav2 goal near the approach
point, waited for termination and a stopped base, then docked directly.
The recorded status 5 with `handed_over: true` describes this cancellation.
Display used direct drive throughout. The older [trace audit](../v6-tiago-park-2026-12-17/README.md)
explains why the original success flags were withdrawn.

## TIAGo upright cylinder

The Display runs used `mobile_fetch_lab_can` and the same two tables.
The 100 g can is 40 mm across and 150 mm tall. Its circular lid supplies
a center but no yaw. The head camera estimated the center from three
frames. The arm pinched across the diameter. The simulator supplied the
measurements used to judge the lift, transport, release and withdrawal.

| Backend | Task | Position error | Lift | Peak carry drift | Peak shift during withdrawal |
|---|---:|---:|---:|---:|---:|
| [MuJoCo](can-mujoco.json) | 119.88 s | 1.2 mm | 99.0 mm | 10.8 mm | 0 mm |
| [PyBullet](can-pybullet.json) | 128.93 s | 3.8 mm | 99.8 mm | 16.7 mm | 0 mm |
| [Isaac Sim](can-isaac6.json) | 214.14 s | 0.1 mm | 99.1 mm | 4.9 mm | 0.01 mm |

These Display runs used direct drive and left the can upright at the
far table through the final stop. The GUI summary of withdrawal
movement was added after the MuJoCo and PyBullet trials.

The [first Isaac attempt](can-isaac.json) rejected 34 camera samples.
The recorded color mask left a convex hull covering 76.4% of the
nominal lid area. On the [same saved frame](sources.json), changing
only the Isaac saturation floor from 40 to 20 brought that to 82.3%.
The required area remains 80%. The [live retry](can-isaac2.json)
estimated the center within 2 mm. The fingers brushed the can during
approach. It tipped and moved about 127 mm before the arm reached the
overhead waypoint.

On [attempt 3](can-isaac3.json), the 180 mm overhead waypoint cleared
the lid. The can moved only 0.01 mm, but the arm stalled on descent.
The wrist joint `arm_6_joint` ended 0.3002 rad short of its goal.
A [150 mm approach](can-isaac4.json) swept the can 113 mm away from
its starting pose. The new 10 mm movement check stopped the arm before
descent. It uses simulator truth to reject a disturbed target. The
camera still supplies the pick position.

For a timeout, look in the final failed stage under `pick_place.result.stages`.
Compare the planned endpoint, the controller's accepted target, the
rate-limited reference and the measured joint position. Read
`controller_status` alongside them. The diagnostic applies to new runs
starting with attempt 5.

[Attempt 5](can-isaac5.json) pinpointed why the descent stopped. The
largest position error was at joint 6, but the controller rejected
the whole command because joint 5 was outside its source bounds.
The [launch profile](sources.json) gave a lower limit of
−2.0943951023931953 rad. Conversion to MJCF rounded this to −2.0944.
The planner now intersects the collision model's limits with the
controller's limits before solving the arm route or a grasp correction.
It reserves up to 10⁻¹⁰ rad or m at each endpoint for interpolation
roundoff. The controller still rejects out-of-range commands.

With the same 180 mm approach, [attempt 6](can-isaac6.json) completed
the descent in 7.70 s. The center of the released can was at
(0.44553, 2.03698, 0.575) m after withdrawal. The head camera supplied
the grasp estimate. The two tables and final docking pose still came
from the known scene and simulator feedback.

### Carry the cylinder with Nav2

The Navigation runs use the same head camera, can and tables. Compare
the time spent on the loaded Nav2 goal with the full task time. Both
costmaps accepted the loaded footprint before dispatch. The fetch
requested cancellation near the approach point, waited for the base
to stop and docked directly using the measured simulator pose.

| Backend | Task | Nav2 leg | Lift | Peak carry drift | Peak shift during withdrawal |
|---|---:|---:|---:|---:|---:|
| [MuJoCo](can-nav-mujoco.json) | 168.90 s | 67.85 s | 95.4 mm | 18.8 mm | 0 mm |
| [PyBullet](can-nav-pybullet.json) | 164.98 s | 34.29 s | 99.9 mm | 26.4 mm | 0 mm |
| [Isaac Sim](can-nav-isaac2.json) | 237.94 s | 55.05 s | 99.3 mm | 6.3 mm | 0 mm |

The [first Isaac Navigation trial](can-nav-isaac.json) delivered the can
in 252.30 s, with 0.02 mm of movement during withdrawal. Its top-level
qualifier failed because it expected a four-value Nav2 pose. The
action records x, y and yaw. Only the later docking pose includes z.
The original failure is preserved. Replaying all six block and cylinder
Navigation receipts with the corrected reader confirmed both costmaps,
the handoff and the final object checks in every case.

On the [fresh Isaac run](can-nav-isaac2.json) the GUI and the qualifier
both confirmed the handoff. The final can center was at
(0.44612, 2.03762, 0.575) m and the peak rotation during withdrawal was
zero at the recorded precision. The outer shell ended during transit.
The qualifier continued under its timeout and recorded both a passing
task and simulator launch exit code 0.

The [RViz view](isaac-nav-carry.png) is a separate capture during that
first Isaac transit. Earlier automatic screenshots read 24-bit BGR
pixels as 32-bit BGRX, so they show stripes. The new decoder respects
both pixel width and row padding. The [manifest](sources.json) includes
hashes of the raw XWD and its decoded PNG.

For Display, run the command below. For Navigation, add `--mode nav`.

```bash
source scripts/ssd_env.sh
sim=mujoco
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=168 xvfb-run -a \
  python3 scripts/qualify_urdf_arm_gui.py --experimental --simulator "$sim" \
  --robot asset_pal_tiago --map mobile_fetch_lab_can --pose-source rgbd \
  --pick-place fetch_can drop_table --task-timeout 620 \
  --output "$ROBOT_LAB_RUNTIME_ROOT/can-$sim-$(date +%s)"
```

## Repeat a Panda trial

After building and sourcing the workspace, select the simulator and
set `part` to `mesh` for the octagon or `arch` for the arch.

```bash
source scripts/ssd_env.sh
sim=mujoco
part=mesh
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=157 xvfb-run -a \
  python3 scripts/qualify_urdf_arm_gui.py --experimental --simulator "$sim" \
  --robot asset_franka_panda_panda --map "arm_pick_place_compound_$part" \
  --pick-place "pickup_stepped_$part" place_table --pose-source rgbd \
  --task-timeout 240 --output "$ROBOT_LAB_RUNTIME_ROOT/$part-$sim-$(date +%s)"
```

For TIAGo use the [GUI command](../v6-tiago-park-2026-12-17/README.md#reproduction)
with `--pose-source rgbd` and select `--mode nav` for Navigation.
Check `clear_arrived` for the final object pose, peak shift and rotation.

The [manifest](sources.json) records the source snapshots and hashes of
the full reports, images, profiles and logs on the SSD. The checked-in
reports omit high-rate traces.
