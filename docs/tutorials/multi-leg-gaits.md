# Six-, eight- and many-legged controls

November 3: [bounded low-relief adaptation and four backend adapters](curves-terrain-concurrency.md) are implemented for the source hexapod, octopod and centipede. Select the backend in Launch; Gait task/maps and commands fill automatically. Actual octopod terrain cases retain their exact measured scope; additional robot/backend/higher-mode qualification remains separate. The passive-wheel snake retains its MuJoCo adapter.

Automatic **Gait map acquisition** and **Gait navigation** now run through Experiments with actual physical outcomes. Nav2 lifecycle activation is checked before dispatch; the independent observer applies the configured CAD-to-drive heading offset. Hexapod acquisition and a physical Nav2 endpoint have measured receipts. [Latest cases and limits](../status/native-workflows-2026-10-27.md).

## December 8: other backends

Saved-map goals for all three models now pass on Isaac too (6/6), and the
hexapod passes on Gazebo (2/3).

- **Isaac speed.** The gait launch runs Isaac physics at 250 Hz, where the
  leg PD is an implicit drive. The robots run at about 0.15× real time
  there, so a 0.5 m goal takes 5–9 minutes. PyBullet stays at 1000 Hz.
- **Physics rate.** `physics_rate:=<Hz>` on `gait_simulator.launch.py`
  overrides the rate.
- **Qualifier.** `scripts/qualify_gait_saved_map.py --launch-arg
  physics_rate:=<Hz>` passes it to every run.
- **Start pose.** AMCL now starts at the configured pose plus only the
  odometry's motion since launch. On Gazebo the hexapod's odometry starts
  at −90°.

[Round](../status/evidence/r106-gait-isaac-rate-2026-12-08/README.md)

## October 27 saved maps and goals

The source hexapod, octopod and centipede now share native Gait controls for
Drive, SLAM, 3D SLAM, localization and navigation. Contact/FK odometry keeps its
KDL chains alive and uses continuous supporting feet. Real map export/reload,
source phase/spine settings and explicit Nav2 goals are implemented.
[Current scoped measurements](../status/workflows-2026-10-27.md) include a
hexapod saved-map Nav2 result and an octopod 3D database; per-model terrain/
recovery/mission/backend acceptance remains open.

Select the **Gait task** in the control column. Connect and Arm before using
Drive or sending a navigation goal. Acquire a map in SLAM/3D SLAM, Save it,
and wait for the actual save result. Pick the saved occupancy YAML for 2D
localization/navigation, or the saved RTAB-Map database plus 3D localization
for a 3D reload. Paths and task choices fill the launch command automatically.
The goal panel can copy the estimated map pose and submits a real Nav2 action.

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=hexapod_ros2 simulator:=mujoco mode:=gait \
  map_name:=nav_empty gait_task:=slam
# After acquiring and saving a real grid:
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=hexapod_ros2 simulator:=mujoco mode:=gait \
  map_name:=nav_empty gait_task:=nav gait_map_yaml:=/workspace/.../map.yaml
```

3D mapping uses `gait_task:=3d_slam`; reload adds
`gait_database:=/workspace/.../rtabmap.db gait_localization:=true`.
Map and costmap subscriptions use `/gait/map`; map/odom transforms and source
spawn geometry remain separate. Gait or spine changes stop motion and require
re-arm. Simulator pose remains visualization/tilt/independent measurement only.

The original October 15 motion-only description below is historical.

The initial extension adds three complete, separately configured robots in
the normal GUI and registry. They use **MuJoCo Display/Gait**, bounded physical
joint PD and source FK/IK. Their bodies stay free in physics. No learned policy,
independent estimation, SLAM, navigation or other-backend support is implied.

| Robot | Physical structure | Source/default schedule |
|---|---|---|
| `hexapod_ros2` | Six legs, 18 leg + two head joints | Pinned MIT CAD/KDL source; authored tripod adapter |
| `lab_octopod` | Eight legs, 24 actuators | First-party primitive geometry; alternating tetrapod |
| `lab_centipede` | Twelve legs, six bodies, five spine joints; 41 actuators | First-party segmented geometry; propagated wave |

The stride length limits how fast each robot can really move. A command above
these rates is scaled down, so the robot turns more slowly than you asked:

| Robot | Highest speed | Highest turn rate on the spot |
|---|---:|---:|
| `hexapod_ros2` | 0.024 m/s | 0.050 rad/s |
| `lab_octopod` | 0.043 m/s | 0.115 rad/s |
| `lab_centipede` | 0.033 m/s | 0.035 rad/s |

These values are computed from each robot's `gait.yaml`
([script](../status/evidence/r106-gait-terrain-2026-12-26/turn_limit.py)). In
simulation on uneven ground the robots came close to these rates or stayed below.

On uneven ground the hexapod and octopod passed every case on all four simulators.
The centipede does not: on some patches of 40 mm relief it turns right too slowly, and on PyBullet
it stops as soon as it starts to walk. Use it on the 8 mm map with MuJoCo, Gazebo
or Isaac ([results](../status/evidence/r106-gait-terrain-2026-12-26/README.md#second-round-december-31)).

Legs and segments stay nested under these complete families. Registry
**Preview 3D** uses the configured source stance. Structural leg-count tags
never grant another robot's controller or mission support.

## Slip and support-loss recovery

In terrain mode, measured contact-kinematic slip (80 ms) or too few supported
feet (80 ms) no longer halts the gait. It pauses: no gait phase advance,
feet returning to the source stance. Walking resumes at half speed for 3 s
once half the feet carry load and slip has been clear for 1 s. One pause is
limited to 10 s and three are allowed per minute; beyond that the gait
stops and needs re-arming. Tilt above 0.65 rad or body contact still stops
immediately. `/gait/state` reports `slip_recovery`. If returning to the
source stance still leaves too few feet carrying load, the controller can
lower unloaded feet within the same recovery window. The [terrain
records](../status/evidence/repeats-2026-12-29/terrain-stops.json)
show where recovery previously stopped.

## Use the GUI

1. Source the SSD/ROS/workspace environment and launch
   `ros2 run robot_lab_gui robot_lab_gui`.
2. Select **Legged robots → Six legs / Eight legs / Many legs and segments**,
   then the complete robot. MuJoCo, Gait and a compatible ground map are
   selected and the command fills automatically. Start with `nav_empty`.
3. Run. In the right **Gait** page, Connect. Wait for fresh actual joints,
   body and foot forces. On flat ground choose **Arm walking**.
   On relief, if fewer than half of the feet carry load, stay disarmed.
   Use **Return to source stance**, enable **Adapt measured low relief**
   and wait for fresh terrain readings. Choose **Settle feet on terrain
   before Arm**. With at least three feet supporting the body, unloaded
   feet lower at up to 5 mm/s without a stride. Watch **Foot adjustment**
   and the measured forces. When at least half the feet support the body
   for 0.2 s, the panel shows **settled**. Choose **Arm walking** separately.
   If the adjustment stops, check the reported cause and return to the
   source stance before retrying. The adjustment times out after 6 s.
4. Open **Drive** for the existing latched seven-button pad, WASD/gamepad,
   increments and strafe. Click again to release a latch. Space/Stop halts
   gait phases and holds the last bounded joint targets. Body momentum and
   contact settling remain physical. Re-arm after Stop/loss.
5. **Return to source stance** moves joint targets at bounded rates. It is
   a posture request, not a get-up/recovery controller. Apply a matching
   tripod/tetrapod default, ripple or wave schedule while held, then re-arm.

Display maintains a physical source stance and refuses walking ownership.
The models do not gain Localization/SLAM/Nav2 merely from having legs or a
MuJoCo range sensor. Terrain, independent odometry/perception, saved-map and
obstacle missions need their own integration and later qualification.

## Run

The same octopod session from a terminal:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=lab_octopod simulator:=mujoco mode:=gait map_name:=nav_empty
```

## Source and physical contracts

The [MIT upstream hexapod](https://github.com/ariegweomamerie/hexapod_ros2)
is pinned to `b146f84d58123caabfcea8fe2a5e2a353acc33de`. Original CAD
descriptions/meshes and license are retained under `robot_lab_robots/hexapod_ros2`.
The KDL conversion is reused unchanged with notice in `robot_lab_utils/vendor`.
The Robot Lab gait, MuJoCo actuator adapter and two other geometries are
authored. They are not the upstream Jazzy/Harmonic runtime or a learned policy.

`scripts/generate_gait_assets.py` generates each complete URDF/configuration.
The identity footprint joint is oriented so the massive trunk is root;
otherwise importing a massless root can discard trunk inertia. Link masses,
inertias, axes and limits are retained. The imported robot's −Y front is
handled by a whole-plant spawn rotation, not altered leg axes. `MjSpec.to_xml`
rounds child masses to six significant digits; the focused mass check uses
that stated serialization bound, while primitive-model masses match tightly.
Source mass totals are 27.4553523 kg, 4.64 kg and 8.16 kg respectively.

PD stays inside each physics step through the existing `JointPDCommand`, with
explicit gains/torque/rotor-inertia contracts. ROS publishes finite joint
targets in the exact source order. The controller bounds joint target rates,
body speed and stride, and interrupts on excessive IK error, actual body
contact, tilt or stale clock/joint/body/contact/operator observations.
Stop/loss freezes gait advancement and holds the current targets; it does not
pin a body or set its velocity directly. Plant-side target loss returns to
the declared source stance; broad loss/reset qualification is still open.

Normal forces on `/gait/contacts` come from actual MuJoCo static-world contacts,
including rigid world flex surfaces. Planned stance phases are a different
field. Initial/reset foot placement casts against the selected world's actual
surfaces with the robot excluded and rejects more than 4 cm initial support
variation. Explicit numeric `spawn_z` bypasses that automatic foot placement.
No physics-time placement correction occurs during walking.

The panel's body pose/tilt is explicitly simulator truth. It supplies the
visualization TF and interruption guard, not independent odometry/SLAM.
Actual reset detection disarms on the engine-time restart even when ROS time
continues. GUI latches clear on observed interruption and require new input.
Real joystick hardware validation remains separate.

## Agent handoff

Read [the actual scope/receipt](../status/gaits-2026-10-15.md), ledger and
provenance beside each model. Reuse `gait_model.py`, `gait_controller.py`,
`gait_simulator.launch.py`, the opt-in `gait_contacts.py` and the original
MuJoCo in-step actuator loop. New gait flags default off for existing robots.
The selected world's collision conversion must exist; no silent empty-world
fallback is accepted in this branch. External worlds whose conversion cannot
be resolved need an explicit adapter before being advertised.

Keep exact-model schedules: do not pad a hexapod policy for eight or twelve
legs. Extend force/contact-aware gait feedback and recovery before terrain
claims, then add independent odometry/IMU/range/RGB-D inputs, saved/reloaded
SLAM and routes. Add other backends with their own physical actuator/clock/
contact contracts. Current runs are short GUI diagnostics, not full acceptance.
Retain the failed inherited-string spawn and discarded-root-mass runs, source
hashes and serialization-bound test failure. Broad campaigns belong to the
later validation lane; remaining R10 marine/fleet features precede R3–R9.
