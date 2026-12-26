# Static world flexes on CELISCA floor 1

On December 26 the [paired comparison](celisca-floor-1.json) on the Jetson
measured a median **2.354 ms** per ordinary physics step and **0.367 ms**
with reuse (6.41×). This comparison used the same private MuJoCo 3.12.0
library in both cases. It times stepping only. It excludes mask updates,
rendering, sensors, ROS and navigation.

The probe was a free 1 kg sphere in the generated `celisca_floor_1.xml`
world with 70,029 collision elements. Each step used identical collision
masks and independent data. The order alternated. Across 400 steps and a
reset halfway through, the probe recorded 400 mesh contacts. The extension
reused the static data 398 times. The initial steps after both resets
recomputed it.

The [comparator](../../../../scripts/compare_static_flex.py) required exact
finite agreement on positions, velocities, accelerations, constraint
forces, contact count, mesh and geometry indices, contact positions,
distances and frames. It also checked vertex positions and element bounds
on three steps. This is one trajectory on one map.

## Reproduce

Follow the [private build and probe instructions](../../../../src/robot_lab_mujoco/vendor/static_flex/README.md)
at `978656544bd6f83095b5c84dc4d8779a782c3396`. The build used the
existing MuJoCo dependency cache and no system library replacement.

- Source `engine_core_smooth.c` SHA-256 `dea0dbe7520a71655623f7da150bce373f861df48539c0303f4989c15c040f0d`
- Local `libmujoco.so.3.12.0` SHA-256 `0b9cd084f189f8ceec5d39a88473eb3d2d15db2cf690b2622dd4418f7ae334ce`
- Build logs and output on the SSD in `$ROBOT_LAB_RUNTIME_ROOT/p4-engine-20261226`
