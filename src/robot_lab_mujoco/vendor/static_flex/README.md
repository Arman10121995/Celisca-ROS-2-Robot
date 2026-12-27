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

## Check Labbot in a complete scene

Capture the XML at the point where the bridge compiles the robot and world.
The clock probe starts the normal headless navigation stack, waits ten
seconds after the clock starts and measures twenty seconds at rest. The
physics profile includes the cumulative number of confirmed calls to the
extension. An activation message alone does not establish reuse.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=181 MUJOCO_GL=egl
for mode in 0 1; do
  LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" ROBOT_LAB_STATIC_FLEX="$mode" \
    ROBOT_LAB_MUJOCO_DUMP_XML="$out/scene-$mode.xml" \
    bash scripts/sim_rtf_check.sh mujoco labbot celisca_floor_1 nav \
    "$out/clock-$mode.json" profile_period_s:=10.0
done
LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  python3 scripts/compare_static_flex.py "$out/scene-1.xml" \
    --steps 1600 --labbot-spawn 0 1.32 0.5 0
```

For `dataset_hospital`, use the corresponding new scene and
`--labbot-spawn 0.55 12.45 0.1 0`. Use a separate output directory for
each map. The offline replay drives the actual wheel actuators at 5/5
then 3/5 rad/s with a reset between segments. Each segment requires an
upright robot, at least ten steps of floor contact per wheel and over
2 cm of horizontal displacement after settling. The two paths must
agree at every step. This comparison checks engine behaviour, independent
of the ROS clock measurement and any Nav2 goal.

## Enable the experimental GUI option

With the private build above, run a separate original-world comparison for
each map. Use the same XML used by the simulator. The second command assumes
the dataset hospital was installed in the standard SSD store.

```bash
LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  python3 scripts/compare_static_flex.py src/robot_lab_maps/mjcf/celisca_floor_1.xml --register
LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  python3 scripts/compare_static_flex.py \
    "$ROBOT_LAB_RUNTIME_ROOT"/external_assets/worlds/dataset_hospital/*/mjcf/dataset_hospital.xml --register
```

Registration requires at least 400 steps, confirmed reuse after each
initialization and real mesh contacts. It records the actual library from
the Linux process mappings, the world XML, linked mesh names and their hashes in
`$ROBOT_LAB_RUNTIME_ROOT/static-flex/<map>.json`. Keep the library in
the SSD runtime store. Repeat the comparison for an older receipt or
after changing the XML, a linked mesh or the private library. The probe
converts Collada files with the same mesh staging code as the simulator.

Choose **Labbot** or **Bumperbot**, **MuJoCo** and the corresponding world.
Under **Options**, select **Reuse static MuJoCo meshes (experimental)**.
The launch command adds `static_flex_engine:=true`. Only the MuJoCo
spawner receives the private library path. The launch checks the XML, mesh
and library hashes and stops if either has changed. A probe does not
qualify the robot for navigation. Clear the checkbox to run normally.

## Compare wheel integration

**Stabilize MuJoCo wheel speed (experimental)** passes
`implicit_wheels:=true`. This selects implicitfast for the whole robot
scene, independently of mesh reuse. To compare reuse under implicitfast,
provide the complete XML saved by `ROBOT_LAB_MUJOCO_DUMP_XML`.
The bridge applies the integrator after loading the XML, so pass it to
the comparator explicitly. Under the same lock as the replay above, run

```bash
LD_LIBRARY_PATH="$out/build/lib:$LD_LIBRARY_PATH" \
  python3 scripts/compare_static_flex.py "$out/scene-1.xml" \
  --steps 1600 --labbot-spawn 0 1.32 0.5 0 --implicit-wheels
```

For Bumperbot, use its own dump and `--bumperbot-spawn`. Coordinates
above are for CELISCA floor 1. For the dataset hospital use
`0.55 12.45 0.1 0`. The two sides of each comparison use the same
integrator. Robot replays cannot register an engine for GUI use.

## Time a moving mission

With the qualification lock held, choose a fresh SSD output path and
an isolated ROS domain. For example, after registering CELISCA floor 1, run

```bash
out="$ROBOT_LAB_RUNTIME_ROOT/p4-labbot-$(date +%s).json"
EXTRA_BAG_TOPICS="/cmd_vel /clock" bash scripts/sim_nav_mission.sh \
  mujoco labbot celisca_floor_1 "$out" static_flex_engine:=true profile_period_s:=10.0
python3 scripts/nav_clock_window.py "$out.tf.bag"
```

Check the mission steps in the JSON file and increasing
`static_flex_reuses_total` in the launch log separately. The clock tool
compares simulated seconds with bag receipt time from the first to last
nonzero velocity command, including stops. It excludes warm-up and shutdown.
A real-time clock alone cannot establish that the robot reached its goals.
