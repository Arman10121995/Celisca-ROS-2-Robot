# Camera-guided manipulation on December 18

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

Both placements ended upright and stationary inside the support after
the arm withdrew. Both estimates agreed with the independently reported
model origin within the 0.1 mm reporting resolution at the default spawn.
The estimator's position bounds were much larger at 8.8 and 9.7 mm.
The first two reports predate the change to the top-level pose label.
Their `perceived.pose_reference` correctly identifies the compound origin.

## TIAGo head camera

The [first Isaac run](tiago-camera.json) docked and rejected all 34 frames
before the 30 s look timeout. No grasp was attempted. The saved frame
showed the block's brightly lit lid near OpenCV HSV (8, 55, 245). The
original minimum saturation was 150. The Isaac binding now uses a 3 × 3
RGB median filter and a minimum saturation of 40. It keeps the original
metric depth, object dimensions and geometric acceptance checks.
Isaac stopped gracefully and the launch exited with code zero even
though the task failed.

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

For TIAGo add `--pose-source rgbd` to its [GUI command](../v6-tiago-park-2026-12-17/README.md#reproduction).
The [manifest](sources.json) records the source snapshots and hashes of
the full reports, images, profiles and logs on the SSD. The checked-in
reports omit high-rate traces.
