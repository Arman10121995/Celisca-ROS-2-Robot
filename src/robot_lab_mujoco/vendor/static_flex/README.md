# Experimental MuJoCo static mesh acceleration

Large Robot Lab worlds use rigid flexes to represent non-convex surfaces.
The world, triangle connectivity and radii stay fixed during simulation.
MuJoCo normally recomputes vertex positions and element bounds even when
every vertex is attached to body zero. The optional engine extension reuses
those arrays for one step. The contact solver, collision masks, step size,
sensor geometry and ROS clocks are unchanged.

## Build a separate library

Use the sourced workspace, a MuJoCo 3.12.0 Python environment and an
unmodified 3.12.0 source directory. The builder checks the engine source
hash, copies the source into a new SSD directory, inserts the local code
in `engine_core_smooth.c` and builds only the library. It does not install
the result. The dependency directory below is the original build's
CMake source cache. Omit that argument to allow CMake to fetch dependencies.

```bash
source scripts/ssd_env.sh
src=/workspace/molar/installs/mujoco-3.12.0
out="$ROBOT_LAB_RUNTIME_ROOT/mujoco-static-flex-$(date +%Y%m%d-%H%M%S)"
python3 scripts/build_static_flex_engine.py "$src" "$out" --dependencies "$src/build/_deps"
colcon build --packages-select robot_lab_mujoco
source install/setup.bash
```

## Compare first

Use a fresh Python process so only the intended MuJoCo library is loaded.
The checker steps a free sphere on a triangle in the chosen map with
standard and accelerated calls to the same build. It alternates call order,
resets halfway through and requires real contacts with the mesh. Any unequal
joint state, contact geometry, constraint force or sampled vertex or bound
fails the comparison. Median step time excludes sensor and ROS overhead.
This check cannot establish a navigation real-time factor.

```bash
LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  python3 scripts/compare_static_flex.py src/robot_lab_maps/mjcf/celisca_floor_1.xml
```

For an isolated experimental session after this comparison, prefix the
normal launch command in a terminal with both environment settings.

```bash
ROBOT_LAB_STATIC_FLEX=1 LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  ros2 launch robot_lab_bringup simulated_robot.launch.py \
  simulator:=mujoco robot_model:=labbot map_name:=celisca_floor_1 mode:=nav gui:=false
```

Keep these settings local to this process. Restart normally to return to
the stock engine. A missing hook or incompatible model leaves standard
stepping active. The hook applies only to the same thread, model and data
for one call. The first step and steps after a time reset use normal updates.
Moving meshes, interpolated flexes, nonempty flex Jacobians, active midphase
and separate tyre stepping do not use this path. Do not opt in for a world
that edits mesh vertices, connectivity, radius or cached bounds in place.
