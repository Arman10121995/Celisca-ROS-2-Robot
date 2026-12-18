# Camera-guided Panda placement of a stepped part

Select the URDF Panda, Display, Stepped part, then choose the RGB-D camera
in the arm panel. The fixed camera observes one red rigid body. The planner
uses the post lid for the center and the rim of the exposed lower foot for
the heading. Neither the object pose from the simulator nor the coordinates
of its spawn are inputs to the fit. The simulator supplies the independent
error measurement and the lift and placement checks.

## December 17 results

| GUI trial | Task | Position error | Lift | Hold drift | Final XY offset |
|---|---:|---:|---:|---:|---:|
| [MuJoCo](stepped-mujoco1.json) | 32.98 s | <0.1 mm | 99.5 mm | 0.7 mm | 2.0 mm |
| [PyBullet repeat](stepped-pybullet2.json) | 40.36 s | 0.9 mm | 99.8 mm | 0.2 mm | 2.4 mm |

Both used three fresh estimates. The final poses were upright and inside
the support, with no measured rotation or translation in the last second.
The independent comparison uses the pose of the model origin.

The [first PyBullet run](stepped-pybullet1.json) rejected 81 frames
without moving to grasp. In a captured 320 × 240 frame the outer pixel
centers of the 68 × 61 mm foot spanned 62.50 × 56.82 mm. At this depth
each pixel spans 2.84 mm. The repeat accounts for up to one pixel of
missing width on each edge. Oversize, off-center and ambiguous fits
remain gated. The MuJoCo result predates this quantization correction.

## Reproduce

From a built and sourced checkout, use a fresh output directory for each
run. Set `sim` to `mujoco` or `pybullet`.

```bash
source scripts/ssd_env.sh
sim=mujoco
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=157 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py \
  --experimental --simulator "$sim" --robot asset_franka_panda_panda \
  --map arm_pick_place_compound --pick-place pickup_stepped place_table \
  --pose-source rgbd --task-timeout 180 \
  --output "$ROBOT_LAB_RUNTIME_ROOT/panda-stepped-$sim-$(date +%s)"
```

[Source and raw file checksums](sources.json). The heading is observable
modulo 180 degrees. These trials use the authored two-part prop at its
default spawn. They leave mesh feet, arbitrary poses and other camera
backends open.
