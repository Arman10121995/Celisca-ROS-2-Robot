# R5.7 Panda pick and place of mesh-foot parts on four simulators

**Status: implemented, experimental. The normal GUI pick and place placed
both mesh parts on MuJoCo, upright and stationary each time:**

- **Convex foot:** 3/3, an octagonal prism.
- **Concave foot:** 3/3, an arch that the MJCF generator splits into convex
  parts.

**The first runs collided each foot as a tetrahedron.** They were measured
before a spawner fix that day and are kept under `superseded-capped-hull/`.

## What was open

- **December 3.** MuJoCo gained payloads with convex mesh colliders, and a
  compiled planning test covered them.
- **Still pending.** A normal GUI grasp and supported release of such a
  part, and concave meshes
  ([R5.7](../../../../ROADMAP.md#r57--manipulators-and-motion-planning)).
- **The gap.** No world had a mesh payload.

## Fixtures

Two copies of `arm_pick_place_compound` (the stepped part, measured on
November 28). Only the foot changes. Mass, inertia, the cylindrical pinch
post and the tables are the same. The Panda's `compound_payloads` binds each
part to `pinch_post`, so the fingers close on the post.

| World | Part | Foot |
|---|---|---|
| `arm_pick_place_compound_mesh` | `pickup_stepped_mesh` | `stepped_foot.obj`: a convex octagonal prism, 68 × 61 × 20 mm, with 10 mm chamfers |
| `arm_pick_place_compound_arch` | `pickup_stepped_arch` | `arch_foot.obj`: an arch, 68 × 61 × 20 mm, with a 40 × 12 mm notch open underneath (concave) |

Both are registered in `sim_maps.yaml` and the registry for all four simulators. Both
are GUI world variants under the arm lab.

## Implementation

### Concave loose-body meshes (`gen_mjcf_worlds.py`)

**The problem.** MuJoCo collides a mesh as its convex hull, which fills
every notch.

**The conversion.**

- A non-convex OBJ/STL collider on a loose body is split with
  [CoACD](https://github.com/SarahWeiii/CoACD) 1.0.14 (MIT; threshold 0.05,
  seed 0; pinned in `scripts/requirements-geometry.txt`).
- The parts are written beside the source world as
  `<stem>-<digest>-hull<i>.obj`. The arch gives three: two legs and the top.
- The body gets one geom per part.
- **Determinism.** Two runs with the same seed gave identical parts.
- **Regeneration.** Parts already beside the world are reused, so
  `--check` regenerates without CoACD. Mesh asset contents now count in the
  world signature.

**The test.** `test_concave_payload_mesh_collides_as_convex_parts_not_its_hull`
drops the arch over an 8 mm post:

| Collision | Arch centre after settling |
|---|---|
| Convex parts | 10 mm: on the floor, straddling the post |
| One mesh, MuJoCo's hull | 17.9 mm: resting on the post |

### Loose-body hulls in the spawner (`mujoco_spawner._stage_world_meshes`)

- **The bug.** The spawner set `maxhullvert="4"` on every world mesh.
  - Static scenery needs it: rigid flexes own its contact.
  - On a loose payload, it reduced the collision to a tetrahedron.
- **How it showed.** The arch part rested tilted 11°, 6 mm low, so the
  planner refused the grasp: "Cylinder must rest upright or on its side",
  0/3.
- **How it hid.** The octagonal foot's tetrahedron happened to stand level,
  so the first convex runs passed.
- **The fix.** Meshes of free-jointed bodies are no longer capped
  (`test_world_mesh_hulls.py`).

## Runs

- **Runner.** `scripts/qualify_urdf_arm_gui.py` through the real Tk launcher,
  headless under `xvfb-run`.
- **Arguments.**
  - `--robot asset_franka_panda_panda --simulator mujoco`;
  - `--mode display --experimental`;
  - `--pick-place <part> place_table`.
- **Commands.** `run.sh` (convex) and `run_arch.sh` (arch), with
  `RUN=1..3`.
- **Poses.** Simulator truth.

| Part | Run | Time | Lift | Offset from the place centre | Height error | Moved in the last second |
|---|---|---|---|---|---|---|
| arch (concave) | 1 | 29.8 s | 99.6 mm | 0.9 mm | −0.1 mm | 0 |
| arch (concave) | 2 | 30.4 s | 99.6 mm | 2.0 mm | −0.1 mm | 0 |
| arch (concave) | 3 | 30.4 s | 99.6 mm | 2.1 mm | −0.1 mm | 0 |
| octagonal (convex) | 1 | 25.6 s | 99.5 mm | 2.8 mm | −0.1 mm | 0 |
| octagonal (convex) | 2 | 27.7 s | 99.5 mm | 2.2 mm | −0.1 mm | 0 |
| octagonal (convex) | 3 | 28.5 s | 99.5 mm | 0.7 mm | −0.1 mm | 0 |

Every stage passed: open, above object, down to grasp, close, lift, over
support, lower, release and retreat. In every run the release check found
the part inside the support, with its orientation aligned.

`superseded-capped-hull/` keeps the runs measured with the capped hulls:

- convex: 3/3, 0.9–5.0 mm, −0.3 mm;
- arch: 0/3, refused before motion.

## PyBullet (`pybullet/`)

Both worlds are now offered on PyBullet, with the same parts.

- **Convex-parts helper.** It moved from the MJCF tool into
  `robot_lab_utils/convex_parts.py`. The PyBullet bridge builds a loose
  body's mesh colliders from the parts stored beside the world, or
  generates them into the SSD cache.
- **Physics test.** `test_mesh_payload_parts.py` checks that Bullet, too,
  straddles the post with the parts and rests on it with one hull.
- **Static copy bug.** The first six PyBullet runs were refused before
  motion: "start pose in collision", the part 2–3 mm into its table
  (`pybullet/superseded-static-copy/`).
  - A contact log showed why. The bridge's static world kept a copy of the
    payload's mesh colliders, and the free part rested on its own copy,
    2.6 cm off and tilted 3.6°.
  - `extract_static_shapes(..., exclude_dynamic_meshes=True)` fixes it, as
    the MJCF generator already did.

| Part | Runs | Time | Lift | Offset | Height error |
|---|---|---|---|---|---|
| octagonal (convex) | 3/3 | 25.6–26.5 s | 99.7 mm | 0.6–7.4 mm | +1 mm |
| arch (concave) | 3/3 | 26.4–26.6 s | 99.7–99.8 mm | 1.0–3.1 mm | +1 mm |

In every run the part ended inside the support, aligned and stationary.

## Isaac (`isaac/`)

Both worlds are offered on Isaac as well.

- **Spawner.** It admits mesh free bodies and expands a non-convex mesh into
  the same stored convex parts. It sends each part's vertices and faces
  inline, because the runtime reads no OBJ. It excludes payload meshes from
  the static world, the PyBullet bug above.
- **Runtime.** It authors each part as a `UsdGeom.Mesh` collider with
  convex-hull approximation, in the free body's model frame. The arch part
  arrived as three convex parts and the post.

| Part | Runs | Time | Lift | Offset | Height error |
|---|---|---|---|---|---|
| octagonal (convex) | 3/3 | 33.6–34.4 s | 98.4–98.6 mm | 0.6–3.7 mm | 0 |
| arch (concave) | 3/3 | 31.8–34.3 s | 98.5–98.6 mm | 1.2–5.5 mm | 0 |

In every run the part ended inside the support, aligned and stationary.

## Gazebo Fortress

The original OBJ collision mesh had no vertex normals. On December 9 DART
ignored the submesh and crashed in ODE. Both workcells now stage the same
triangles in binary STL with face normals on the SSD. Rendering still uses
the OBJ. The free-body bridge sends live model poses to the arm executor.

| GUI trial | Task time | Lift | Hold drift | Final XY offset |
|---|---:|---:|---:|---:|
| [Octagonal foot, Dec 9](gazebo/gazebo-gui-mesh-part-run1.json) | 28.02 s | 95.9 mm | 1.1 mm | 16.5 mm |
| [Arch, Dec 17](gazebo/gazebo-gui-arch-part-run1.json) | 26.50 s | 95.7 mm | 8.4 mm | 23.5 mm |
| [Octagonal repeat, Dec 17](gazebo/gazebo-gui-mesh-part-run2.json) | 28.88 s | 93.8 mm | 0.2 mm | 3.2 mm |
| [Octagonal after shutdown fix, Dec 17](gazebo/gazebo-gui-mesh-part-run3.json) | 26.31 s | 96.6 mm | 2.9 mm | 68.5 mm |

Both parts ended upright inside the support with zero measured motion over
the final observation window. The first three shutdowns escalated to SIGKILL for the
articulation relay after the task. The first December 17 launcher attempt
with Python user packages disabled lacked `jsonschema` and ended before
the simulator started. [Source revisions and raw file hashes](gazebo/sources.json).

A diagnostic run found the arm relay waiting in ROS publisher destruction.
The first diagnostic failed to start due to a temporary signal handler
syntax error. After correcting that, the trace showed the wait in
`rclpy.publisher.destroy`. We capped the default Cyclone DDS writer linger
time at 50 ms for this relay alone. Operator-supplied DDS settings take
precedence. The [shutdown probe](gazebo/relay-shutdown.json) and the
last GUI repeat both showed the relay and pick-and-place node exiting
cleanly. The Gazebo wrapper still required SIGTERM after five seconds in
the GUI. The last part stayed fully supported but finished 68.5 mm off
center, so this evidence does not establish precision placement.

Run from the sourced workspace. Replace `arch` with `mesh` in both names
for the octagonal part and choose a fresh output directory for each run.

```bash
xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py --experimental \
  --robot asset_franka_panda_panda --simulator gazebo \
  --map arm_pick_place_compound_arch --pick-place pickup_stepped_arch place_table \
  --task-timeout 180 --output "$ROBOT_LAB_RUNTIME_ROOT/panda-arch-repeat"
```

## Limits
- **Narrow coverage.** One start pose and truth poses.
- **Planner geometry.** The planner keeps each mesh's enclosing hull, which
  is conservative near a notch.
- **Not covered.** A concave feature that the placement depends on (for
  example, seating the arch over a rail), and RGB-D pose estimation of mesh
  parts.

## Files

- `mujoco-gui-{mesh,arch}-part-run{1,2,3}.json`: the qualifier reports, with
  launch profile, model hashes, stages and the GUI rows.
- `runtime-sha256.txt`: hashes of the logs and screenshots in
  `robot_lab_runtime/r57-mesh-payload-20261207` (`capped-hull/` holds the
  superseded runs).
