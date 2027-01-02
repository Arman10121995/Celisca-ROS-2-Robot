# Pro630 with F100 gripper

One normal Robot Lab GUI run on the Jetson used
`asset_elephant_myagv_pro_pro630_f100`, MuJoCo, `nav_empty` and Display.
The **Mobile arm → Gripper** Open and Close buttons drove the actual shaft
and five observed followers. The operator used **End session** and the owned
launch exited cleanly. The raw values and exact generated launch command are
in [the GUI report](gui-gripper-result.json). [Runtime hashes](runtime-sha256.txt).

| Command | Target | Measured leader | Largest settled follower error | First within 0.03 rad |
|---|---:|---:|---:|---:|
| Open | 1.000 rad | 0.999997 rad | 0.0000068 rad | 2.21 s |
| Close | 0.000 rad | 0.000003 rad | 0.0000071 rad | 2.23 s |

## Gazebo Harmonic linkage fixture

A fixed-flange fixture used the installed F100 geometry, Gazebo Harmonic
8.15.0 and Bullet Featherstone. Native SDF mimic constraints connect all
five passive followers to the one effort-controlled shaft. Using the
original link inertia alone, the shaft oscillated and missed its target.
An added shaft inertia of 0.003 kg·m² stabilized the fixture.

With a 0.05 N·m external wrench on the left follower, the hold command
changed by 0.0462 N·m at the single shaft. Peak shaft command was 0.182 N·m,
peak measured angular speed was 0.284 rad/s, and all five follower angles
tracked within 0.000001 rad. The receipt records raw artifacts and the
installed model hash.
[Fixture receipt](gazebo-harmonic-linkage-fixture-2026-11-28.json) · [Gazebo wrench interface](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1ApplyLinkWrench.html).

## Gazebo Harmonic bilateral contact (Claude, November 28)

**Status: implemented, experimental.** In the same fixture, both fingers now hold the real short block. This is a component fixture, not a mounted or mobile fetch.

Three problems were found:

- **No contact messages.** The earlier contact stage heard nothing because the pad sensors publish on the scoped default topics (`/world/<w>/model/<m>/link/<l>/sensor/<s>/contact`). The custom `<topic>` is ignored.
- **Wrong collision names.** Bullet Featherstone credits contacts to the mount or finger collision even where only the pad can reach. Contact is therefore judged per finger link.
- **Linkage bar in the way.** The `left3` bar stopped the 40 mm test cube, both at its old pose and when squared to the pads.

Results with the 40 × 40 × 90 mm short block, long axis along the fingers and squared to the pad faces:

| Case | Result |
|---|---|
| Static block, centre x 0.177 m, 2 runs | Both fingers 2.4–3.5 N, no load on the linkage bar, shaft 0.49 rad |
| Free 40 g block, centre x 0.187 m | Held at 3.03 N on each finger, drift below 1 mm over 10 s |
| Pull-out along the fingers, 0.39 N (1× weight) | Slip 0.15 mm |
| Pull-out, 1.57 N (4× weight) | Slip 0.47 mm |
| Free block, centre x 0.177 m | Pushed out of the jaws at spawn, never gripped |

The mounted F100 in Harmonic (base, arm, gravity) and its GUI fetch remain open.
[Bilateral contact receipt](gazebo-harmonic-bilateral-contact-2026-11-28.json).

The isolated Humble `gz_ros2_control` build now links to Harmonic
`libgz-sim8`. Run `scripts/provision_harmonic_ros2_control.sh` from the
workspace to reproduce the pinned build and check the library.
[Upstream build instructions](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html#building-from-source).

## Mounted Harmonic test

The first complete mounted screen used ROS effort commands for the arm and
velocity commands for the wheels. All three controllers activated and
independent body odometry measured 142 mm of forward travel. The jaw rate
peaked at 28.4 rad/s and the arm oscillated. The effort screen failed.
[Effort screen](gazebo-harmonic-mounted-effort-screen-2026-11-28.json).

The `native` candidate runs the seven force-limited position controllers
at the Gazebo physics step. The four wheels keep ROS 2 velocity controls.
The five gripper followers keep native SDF mimic constraints and report
their observed state. Six scoped topics provide distal finger-link contact
data for loaded trials. The mounted qualifier uses independent Gazebo
body odometry to time an unloaded open, close, forward, strafe and stop
sequence. It saves the observed joint positions, velocities and chassis
trajectory on the SSD.
[Harmonic position controller](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointPositionController.html).

In the direct run, the mounted jaw settled at 0.550 rad open and within
0.000034 rad of closed. Peak jaw speed was 0.192 rad/s and the largest
follower error was 0.0000063 rad. The chassis travelled 451 mm forward and
111 mm laterally, with 0.61 mm post-stop drift. The strafe was short of the
150 mm gate, so the full mounted screen remains open.
[Direct mounted receipt](gazebo-harmonic-mounted-native-screen-2026-11-28.json).

Changing all 60 passive roller triangles to convex hulls kept the same
CAD shape. Gazebo reported only roller links touching the floor in the
observed driving phases. Lateral travel fell to 25 mm, so the candidate
retains the original roller collision representation. A second comparison
with two friction directions in a private Featherstone build reached 117 mm
of lateral travel with the original geometry, still short of the gate.
[Convex roller comparison](gazebo-harmonic-mounted-convex-roller-screen-2026-11-28.json) · [Gazebo 7.9 mesh contact source](https://github.com/gazebosim/gz-physics/blob/gz-physics7_7.9.0/bullet-featherstone/src/SDFFeatures.cc#L1036-L1168).
[Private solver comparison](gazebo-harmonic-mounted-two-friction-screen-2026-11-28.json).

On a sourced development checkout with the Harmonic overlay provisioned,
set `asset_dir` to the installed F100 integration directory and run:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source scripts/ssd_env.sh
run=$(mktemp -d "$ROBOT_LAB_RUNTIME_ROOT/gazebo_harmonic/mounted-f100-XXXXXX")
python3 scripts/prepare_f100_harmonic.py --urdf "$asset_dir/drive.urdf" \
  --arm-control native --output "$run/model"
flock -w 600 "$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock" \
  python3 -s scripts/qualify_f100_harmonic_mounted.py --model "$run/model" \
  --asset-receipt "$asset_dir/integration.json" --output "$run/mounted" \
  --ros-domain 152
```

Use a new SSD output directory and add `--via-ros` to exercise the shared
ROS drive and articulation topics through the experimental Harmonic adapter.
In that mode the adapter also supplies `/clock`, `/odom/ground_truth` and
`/robot_lab/control_reset`. An optional `--physics-engine` selects a private
Harmonic engine by absolute path and records its SHA-256 in the report.

Use `--grasp-fixture` with direct controls for a separate development test.
It places the real 40 g short block on a cradle aligned to the measured
flange, removes the cradle after observing both finger-link contacts, then
checks for unsupported hold, loaded straight motion and settled release
onto a second support. This fixture starts with assisted block placement.
The normal GUI fetch remains a separate acceptance case.

The first shared-ROS physical run stayed in neutral, and the first mounted
block fixture stopped at flange-pose acquisition. The adapter now relays
Gazebo observations from its ROS executor, and the qualifier waits for
acknowledgement of gripper targets. A physical retry received five fresh
articulation states before repeatedly losing feedback. The next revision
uses the lower-rate body stamp as the ROS clock, services ROS callbacks
between explicit control updates and logs the age of each feedback stream.
The runtime warning identified body feedback while measured joints remained
fresh. Planar velocity now comes from successive finite body poses, so
the controls can use valid poses even when a native twist field is invalid.
The block fixture now places the cradle
using source flange kinematics, measured arm joint positions and independent
chassis pose. It observes the block through its own Gazebo odometry. A
separate live ROS/Gazebo transport check with supplied joint and body messages exercised
the jaw reference and four wheel commands. The physical retries are pending.
[First shared-ROS and grasp attempts](gazebo-harmonic-mounted-ros-and-grasp-attempts-2026-11-28.json).

With source-kinematic alignment, the 40 g block stayed in the mounted jaw
after its support was removed. The chassis drove 271 mm under gravity. In
the sampled carry window the left and right finger links stayed above 2.47
and 2.59 N. Recomputing the block position in the observed flange frame gave
3.3 mm maximum drift. The previous world-translation comparison stopped
this run before release. The qualifier now uses the flange-relative
measurement throughout the carry and still requires actual contact with
the named delivery support after opening.
[Mounted unsupported hold and carry](gazebo-harmonic-mounted-unsupported-carry-2026-11-28.json).

The repeat completed supported release. The 40 g block stayed within 3.4 mm
of its starting flange offset through 271 mm of straight base travel. The
finger-link force stayed above 2.47 N in the carry window. During the final
two simulated seconds the placed block remained stationary, the fingers
registered zero load and the delivery support registered 0.392 N. Initial
placement used the cradle and delivery used the inserted support.
[Completed mounted fixture](gazebo-harmonic-mounted-supported-release-2026-11-28.json).

### Dedicated CAD pad feedback

Harmonic Featherstone can attribute child shapes on a compound rigid link to
its first collider. The `--split-pads` candidate moves each pad collision to
its own fixed link, with the original pose, mesh and surface parameters. The
link and parent share the original inertial frame and divide the mass and
tensor 5/95, preserving the total rigid inertia. The contact reader accepts
the exact pad and payload collision names and expires loads from old steps.
Featherstone reports the collision normal multiplied by impulse divided by
the step duration. [Upstream contact implementation](https://github.com/gazebosim/gz-physics/blob/gz-physics7_7.9.0/bullet-featherstone/src/SimulationFeatures.cc#L305-L339).

Use the existing pinned installed `drive.urdf` and the controller overlay.
Source the ROS workspace and `scripts/ssd_env.sh`, then run on the SSD:

```bash
python3 -s scripts/prepare_f100_harmonic.py --urdf "$asset/drive.urdf" \
  --output "$run/model" --arm-control native --split-pads
flock -w 120 "$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock" \
  timeout --signal=INT --kill-after=25s 195s \
  python3 -s scripts/qualify_f100_harmonic_mounted.py \
  --model "$run/model" --asset-receipt "$asset/integration.json" \
  --output "$run/mounted" --ros-domain 152 --grasp-fixture
```

The qualifier records both named pad forces, pose relative to the flange,
delivery support load and release stability. Repeat with `--via-ros` and a
fresh output directory to check the pad values on the shared articulation
state during carry.

On December 3 the mounted direct-control fixture carried the 40 g block
270 mm with at least 2.682 N on each dedicated pad. Maximum flange-relative
drift was 3.60 mm. At final release the pads unloaded, and the delivery
support bore 0.392 N. [Mounted pad trial](gazebo-harmonic-dedicated-pad-fixture-2026-12-03.json).

The shared ROS repeat observed at least 2.567 N on each pad during the
requested carry. The base moved only 1.09 mm because the 0.0123 rad follower
error exceeded the 0.010 rad coupling limit. The limit remains in effect.
The experimental GUI candidate selects Fetch on `mobile_fetch_lab_f100`.
Completion requires the normal GUI workcell mission.
[Shared ROS attempt](gazebo-harmonic-dedicated-pad-shared-ros-2026-12-03.json).

A weaker 0.467 rad reference allowed the assisted shared-ROS fixture to
carry the block 157 mm with at least 1.193 N per pad. The released block
unloaded both fingers and the support carried 0.392 N. It settled 37.9 mm
from the intended center, beyond the 25 mm gate. The fixture now waits
for measured chassis stop before adding the support and reopening.
[Reduced-squeeze attempt](gazebo-harmonic-shared-ros-reduced-squeeze-2026-12-09.json).

### Normal GUI Fetch approach (December 9)

All 19 command gaps in the December 3 drive sample exceeded the 350 ms
watchdog. The median was 415 ms. The workcell now renews drive commands
on a steady clock and keeps arm waypoints paced by simulation time. An
unassisted normal GUI attempt reached the pickup dock in 49.33 wall
seconds, 4.25 mm from its target. It stopped at the arm-planning handoff
when the callback's queued feedback aged out. The execution path now
waits for new feedback after planning and rejects a moved base or payload.
[Measured approach and failed handoff](gazebo-harmonic-gui-fetch-cadence-2026-12-09.json).

The next GUI run passed that handoff and completed Open in 22.13 wall
seconds. It then hit the 30-second wall deadline during `above_object`,
with the worst arm joint still 0.1071 rad from its target. The Gazebo
workcell now gives arm stages 30 simulated seconds with a 120-second
wall limit. The next run reached the dock to 3.76 mm and opened, but the
shoulder still missed the above-object target by 0.1456 rad at the deadline.
Across 194 measured nonzero drive-command gaps during that attempt, the
median was 100 ms and none exceeded the 350 ms lease. The experimental
workcell now applies URDF gravity moments to the six arm joints from the
measured configuration. The native controllers retain the original
position and effort limits. With compensation, the GUI opened, reached
above the block and replanned after 6.61 mm of projected base drift. Its
second Open held all six gripper joints at 0.997 rad, but the wall-time
settling window retained too few samples at the simulator's pace. Settling
histories now follow the same simulation clock as the waypoints.

## Normal GUI Fetch (December 17)

One experimental Display run succeeded on the short-block map. In a
sourced workspace with the isolated Harmonic runtime installed, run

```bash
source scripts/ssd_env.sh
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=151 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py \
  --experimental --simulator gazebo --robot asset_elephant_myagv_pro_pro630_f100 \
  --map mobile_fetch_lab_f100 --pick-place fetch_block drop_table \
  --task-timeout 640 --output "$ROBOT_LAB_RUNTIME_ROOT/f100-fetch-$(date +%s)"
```

The integral-control attempt failed during Open and was discarded. The
open housing had only 2.7 mm planned clearance to the block. The stock
[Featherstone mesh path](https://github.com/gazebosim/gz-physics/blob/gz-physics7_7.9.0/bullet-featherstone/src/SDFFeatures.cc#L1199-L1248)
adds 10 mm of margin. Using the convex hull of that already convex housing
allowed descent. The next run squeezed the block until follower deviation
reached 0.0291 rad. Lift remained inhibited and the retry timed out.

With the bilateral 0.7 N cutoff, the shaft reference held at 0.4875 rad.
The close stage measured 1.074 and 1.467 N. Peak follower deviation in
the sampled bilateral closure was 0.0062 rad, within the original 0.010
rad gate. The block rose 42.2 mm with 0.1 mm hold drift. The 301.47 s
loaded route ended at (0.4505, 1.5117) m, with 21.4 mm maximum carry drift.
After retreat the block was stationary, aligned and inside the table at
(0.4516, 1.9563, 0.5450) m. The base cleared the table and the session
closed normally. The complete task took 576.91 wall seconds.

This used simulator poses and direct motion, with no cradle or separate
fixture assistance. No other map, sensor source or Nav2 route is covered.
[GUI result](gazebo-harmonic-gui-fetch-2026-12-17.json) ·
[Attempts, source hashes and odometry](gazebo-harmonic-gui-grasp-2026-12-17.json).

## Normal GUI workcell Display (December 3)

The normal **Launch → Run** path started the registered short-block world
with the installed F100 on Gazebo Harmonic. **Mobile arm** measured
0.9974 rad at Open, 0.0026 rad at Close and 53.68 mm for the calibrated
54 mm request. End session exited cleanly. This qualifies the manual jaw
screen in the experimental Display setup on `mobile_fetch_lab_f100`.
The workcell stages an independent block pose publisher. The regular Fetch
sequence still requires pad-level contact qualification and a complete run.
[Normal GUI workcell receipt](gazebo-harmonic-gui-workcell-gripper-2026-12-03.json).

On the unloaded qualification slab, the shared ROS controls drove 443 mm
forward and 99 mm laterally. The lateral feedback experiment also drifted
116 mm backwards during strafe. The Display adapter therefore uses the
bounded mecanum inverse without that feedback term. The lateral travel
target remains 150 mm in four simulated seconds.
[Shared-drive comparisons](gazebo-harmonic-shared-drive-retries-2026-12-03.json).

A run through the normal workcell launch and keyboard velocity mux then
measured 432 mm forward, 110 mm laterally and 30 mm of cross-axis drift
during the sideways command. Independent object odometry held the named
block at its original pickup pose, and the base remained within 0.1 mm of
its stop over the final sampled second. The strafe missed the 150 mm gate.
[Normal workcell drive receipt](gazebo-harmonic-workcell-drive-2026-12-03.json).

### December 17 lateral motion comparisons

The same unloaded Display launch and keyboard topic commanded 0.1 m/s
forward for four simulated seconds, stopped, then commanded 0.1 m/s to
the side for four seconds. Chassis odometry supplied the displacement.
The sampler checked that the block stayed within 8 mm of its initial pose.

| Variant | Forward | Lateral | Cross-axis motion | Stop drift |
|---|---:|---:|---:|---:|
| December 3 baseline | 432 mm | 110 mm | −30 mm | 0.04 mm |
| Bounded slip feedback | 434 mm | 82 mm | −17 mm | 0.56 mm |
| Capsules matching the roller extents | 383 mm | 29 mm | −12 mm | 0.14 mm |
| Original mesh with explicit Bullet friction and no torsional friction | 432 mm | 77 mm | −40 mm | 1.08 mm |

The 150 mm lateral threshold remains open. None of the three variants
improved lateral travel, so the control law and roller contacts from the
successful fetch remain in use. The three trials measured zero block
displacement. [Drive comparisons](gazebo-harmonic-strafe-feedback-2026-12-17.json).

### December 18–19 drive results

All trials used the unloaded F100 on `mobile_fetch_lab_f100` with
the same four-second forward and lateral commands at 0.1 m/s. The
first four variants used a private copy of the staging code. The last
two used the installed rate selector and the checker below. The checker
compares the peak block displacement with 8 mm. Earlier probes compared
only the starting and ending positions. No trial measured block movement.

| Setting | Forward | Lateral | Cross-axis motion | Stop drift |
|---|---:|---:|---:|---:|
| 2000 Hz | 431 mm | 52.6 mm | −20.2 mm | 3.09 mm |
| 1000 Hz, redistributed roller inertia | 434 mm | 0.1 mm | 16.3 mm | 0.01 mm |
| 500 Hz | 433 mm | 139.3 mm | −14.5 mm | 0.10 mm |
| 400 Hz, private staging | 438 mm | 146.3 mm | −11.3 mm | 0.75 mm |
| 400 Hz, installed | 435 mm | 153.0 mm | −13.8 mm | 1.01 mm |
| 400 Hz, installed repeat | 434 mm | 143.0 mm | −17.4 mm | 0.75 mm |

Only one run exceeded 150 mm. The result depends on the integration
step, and the same setting did not repeat. The default stays at 1000 Hz.
The inertia experiment used a uniform cylinder approximation for each
roller, adding the rotated difference to its wheel core. The stock
roller mass distribution and collision meshes remain in use.
[Run records and hashes](gazebo-harmonic-strafe-2026-12-19.json).

The [400 Hz GUI delivery](gazebo-harmonic-fetch-400hz-2026-12-19.json)
stopped at closure after 243.84 s. The first grasp displaced the block
by about 12 mm. The controller reopened, retracted and planned from its
new position. The second closure ended with pad forces of 1.873 and
6.302 N, 0.0851 rad maximum follower error and three arm joints outside
the 0.010 rad settling limit. No lift was authorized. The 1000 Hz
delivery remains the only measured Harmonic delivery profile.

### Roller traction and loaded repeats

On December 19 the same 1000 Hz workcell was tested with different
Bullet contact properties on the 60 passive rollers. All other collision
materials and joint limits stayed in place. The first six trials recorded
the settled position. The last two also checked position at the end of
the four-second command. All measured zero peak block displacement.

| 1000 Hz trial | Forward | Lateral at release | Lateral after settling | X drift during strafe |
|---|---:|---:|---:|---:|
| Lateral wheel target equivalent to 0.21 m/s | 433 mm | — | 84 mm | −33 mm |
| Lateral wheel target equivalent to 0.055 m/s | 433 mm | — | 80 mm | −20 mm |
| Convex roller collision hulls | 390 mm | — | 25 mm | −26 mm |
| Bullet friction 1.3, friction2 1 | 434 mm | — | 195 mm | −28 mm |
| Same settings, installed | 433 mm | — | 186 mm | −28 mm |
| Bullet friction 1, friction2 0.2 | 430 mm | — | 286 mm | −3 mm |
| Same settings, installed | 429 mm | 292 mm | 294 mm | −6 mm |
| Installed repeat | 429 mm | 294 mm | 296 mm | −7 mm |

[Drive measurements and source hashes](gazebo-harmonic-roller-traction-2026-12-19.json).
The low transverse friction setting passed both unloaded repeats but
[failed the loaded GUI check](gazebo-harmonic-transverse-closure-2026-12-19.json).
At closure both pads reported load. Wrist joint 5 remained 0.0126 rad
from target, outside the 0.010 rad tolerance. The controller withheld lift.

The separate [PyBullet GUI repeat](bullet-gui-fetch-repeat-2026-12-19.json)
finished in 292.75 s with a 45.5 mm lift and 8.9 mm maximum carry drift.
After release the base withdrew 569 mm. The independent block pose showed
no measurable shift during withdrawal. This was Display with direct drive
and simulator object poses.

### December 20 workcell trials

The first Harmonic trials staged the FUJI roller contacts on the short-block map with
Bullet `friction=1.3` and `friction2=1`. The plugin applies the first value
to both the friction scalar and the multiplier along the roller axle.
These are lab simulation settings. The wheel meshes, all 60 passive joints,
arm limits, 1000 Hz step and gripper linkage are unchanged. The other
Harmonic maps keep their original materials.

| Installed run | Forward | Strafe at release | Settled strafe | X drift | Stop drift |
|---|---:|---:|---:|---:|---:|
| 1 | 434 mm | 192.5 mm | 195.1 mm | −37.1 mm | 0.30 mm |
| 2 | 433 mm | 191.9 mm | 193.9 mm | −17.6 mm | 0.25 mm |

[Independent odometry and wheel rotations](gazebo-harmonic-roller-traction-2026-12-20.json)
show zero block motion during both drives. The first
[GUI fetch](gazebo-harmonic-tread-lift-2026-12-20.json) closed with
1.44 and 1.66 N on the pads. One pad lost contact during lift and the
controller stopped.

For the next trial, the bridge combined the chassis world pose and
model-relative flange pose from each SceneBroadcaster snapshot. The
[first alignment run](gazebo-harmonic-tool-decoder-2026-12-20.json)
stopped before closure because Gazebo transport loaded before the Python
pose descriptors. The fix loads the descriptors first and checks that
the nested pose is accessible at startup. The fetch waits for fresh
tool feedback before leaving the start. Only distinct timestamps can
supply the three samples used for alignment.

The [PyBullet Navigation trial](pybullet-navigation-lift-2026-12-20.json)
used the normal GUI with AMCL, A* and DWB. The block rose 31.9 mm.
Both pads still reported contact, but the 50 mm lift request requires
more than 40 mm of measured rise. The run stopped before Nav2 transit.
The next profile requested a steady heartbeat. The initial launch
change read that option only in Display, where the Navigation condition
could never hold. The later [room comparison](#short-block-room-comparison)
confirmed this on the live node and led to a launch correction.

### Turning with the block and settling the wrist

The [next loaded run](gazebo-harmonic-loaded-turn-2026-12-20.json)
corrected the open-jaw offset from 7.02 mm to 0.39 mm and lifted the
block 46 mm. The chassis stalled mid-turn near 0.826 rad despite a
0.15 rad/s command. We stopped the run with the loaded footprint active.
The workcell now uses the December 19 low transverse friction setting
(`friction=1`, `friction2=0.2`). In the [next approach](gazebo-harmonic-tool-settling-2026-12-20.json)
the tool reported three fresh poses but the wrist was still moving
when the four wall seconds ran out. Alignment now waits up to four
simulated seconds with fresh samples and a 40 s wall limit. Missing
feedback still times out after four wall seconds.

The [unloaded turn check](gazebo-harmonic-drive-turn-2026-12-20.json)
measured 295 mm lateral travel at release and 297 mm after settling.
Open-loop wheel commands turned the chassis only 1.154 rad in 12 s.
During pure pivots the bridge now integrates the difference between
commanded and measured yaw rate. With the arm extended the extra wheel
demand is limited to 40% of the command and 0.06 rad/s of equivalent
chassis rotation. Stop, translation and direction reversal discard
accumulated error.

The upright travel setting applies only when all six arm axes are
within 0.05 rad of zero. It doubles the integral gain and limits extra
yaw demand to the smaller of the requested magnitude and 0.15 rad/s.
The same mecanum acceleration and wheel limits still apply. The loaded
delivery below predates the upright adjustment.

| Upright arm trial | Lateral travel before release | Turn in 12 s | Combined result |
|---|---:|---:|---|
| Open loop | 295 mm | 66.1° | Short turn |
| Correction capped at 0.06 rad/s | 294 mm | 83.7° | Short turn |
| Correction capped at 0.10 rad/s | 280 and 297 mm | 87.0° and 83.6° | Both turns short |
| Faster correction capped at 0.15 rad/s | 286 and 301 mm | 92.8° and 97.1° | Both passed |

Both final runs used the normal keyboard mux at 1000 Hz physics. The
block remained stationary. Their last-second rotation after stopping
was 0.00103 and 0.000012 rad. The 1.8 rad target corresponds to 103.1°,
so both turns remained below the ideal command despite passing the
90° minimum.

The [next PyBullet approach](pybullet-navigation-approach-2026-12-20.json)
stopped before descent. The base shift projected to 4.71 mm of tool
drift after two replans. These early Navigation trials used the default
timer, including the 549.48 s delivery below.

### December 20 deliveries

These normal GUI runs used the F100 variant on `mobile_fetch_lab_f100`,
simulator object poses, `fetch_block` and `drop_table`. Each receipt
records the starting revision and source hashes, including uncommitted
changes. Times cover the task after the GUI request.

| Run | Lift | Peak carry drift | Task time | Outcome |
|---|---:|---:|---:|---|
| [Gazebo Harmonic Display](gazebo-harmonic-gui-fetch-2026-12-20.json) | 46.2 mm | 22.1 mm | 541.25 s | Placed and withdrew |
| [Isaac Display repeat](isaac-gui-fetch-repeat-2026-12-20.json) | 47.7 mm | 16.0 mm | 776.93 s | Placed and withdrew |
| [PyBullet Navigation](pybullet-navigation-pad-loss-2026-12-20.json) | 45.7 mm | — | 251.68 s | Stopped on the loaded Nav2 leg |

The Harmonic run used 1000 Hz, low transverse friction and bounded
yaw correction. Two raised alignment moves reduced the error from
6.52 to 1.13 mm. RViz received file URIs and logged zero mesh retrieval
errors. Isaac corrected 7.74 to 0.51 mm. Neither block translated
measurably during withdrawal.

Both PyBullet costmaps accepted the loaded footprint. The last sample
measured 2.70 N on the left pad, zero on the right pad and 2.73 N on
the non-pad portion of the right jaw. The controller canceled Nav2
and retained the footprint. A jaw measurement cannot satisfy the
right pad check.

The [slower PyBullet Nav2 run](pybullet-navigation-handoff-2026-12-20.json)
kept both pads loaded. The live controller reported 0.075 m/s maximum
translation and 0.15 rad/s maximum rotation. Nav2 returned status 5
after a requested handoff at 95.27 s. Docking error later grew to
27.2 mm and we stopped the simulation. The same small corrections
reached both command topics. Loaded scaling had halved the 0.014 m/s
docking floor. The next revision preserves that floor during direct
docking after Nav2, subject to the loaded speed cap and slew limits.

### PyBullet Navigation delivery

The [next GUI request](pybullet-navigation-delivery-2026-12-20.json)
completed in **549.48 s**. It used the experimental F100 profile on
`mobile_fetch_lab_f100` with A*, DWB, AMCL and simulator object poses.

1. The F100 lifted the 40 g block 46.5 mm. The pads measured 2.75 and
   2.53 N. Both local and global costmaps confirmed the payload footprint.
2. The loaded Nav2 action ran for 87.92 s. The executor requested
   handoff, waited for status 5 (canceled) and a stopped chassis, then
   took over direct docking. The simulator still measured 242 mm to the
   Nav2 target and an AMCL position error of 141 mm at handoff.
3. Direct docking reached (0.4479, 1.5106) m with no recapture. Peak
   movement of the block relative to the chassis was 10.8 mm.
4. The block stayed aligned inside the support. The base withdrew
   569 mm. Both peak shift and rotation rounded to zero during withdrawal.

This measures one mixed Nav2 and direct-drive delivery. The 141 mm
localization error matters for any workflow that relies on AMCL for
final alignment. The fetch used simulator feedback for that step.
The original error compares the latest AMCL reading with the chassis
at the stop. New receipts also include `localization_at_sample` when
simulator odometry brackets the AMCL timestamp within 150 ms. Its
`error_m` compares the two poses at the same time and
`travel_to_stop_m` measures subsequent displacement. These fields
were unavailable in this run.

### Short-block room comparison

The open room contains only two tables above the floor. The new
`mobile_fetch_lab_f100_walled` keeps those tables, the block and the
spawn unchanged. It shares the static occupancy grid of
`mobile_fetch_lab_walled`. Its perimeter, pillar and cabinet provide
lidar landmarks. See [generation and use](../../../tutorials/myagv-pro.md#compare-the-open-and-walled-rooms).

Both preliminary PyBullet Navigation runs used a 470 mm pickup distance,
the original AMCL settings and the default simulation timer. At startup
the [open room](pybullet-room-open1-2026-12-20.json) returned a median
138 of 640 beams. The [walled room](pybullet-room-walled1-2026-12-20.json)
returned 640. During the approach, median timestamp-matched AMCL position
errors were 10.8 and 9.5 mm respectively across eight estimates each.
Neither run reached the loaded leg. The open-room base shifted out of
reach and the walled run rejected 31.3 mm projected tool drift.

The node's parameter service reported `steady_command_timer=false`
on both runs. The launch now sets it on the actual Navigation node.
The command heartbeat uses wall time while arm waypoints advance in
simulation time. The PyBullet Nav2 pickup now aims 455 mm from the block
to allow for chassis motion. The 370 mm clearance requirement, 5 mm
docking tolerance and pregrasp drift checks remain in force.

The [second open](pybullet-room-open2-2026-12-20.json) and
[second walled](pybullet-room-walled2-2026-12-20.json) runs confirmed
`steady_command_timer=true` on the running node. The open-room approach
stopped at 4.98 mm projected tool displacement after one replan. The
walled run stopped at 23.23 mm after two replans. The block remained on
the pickup support. The median approach errors were 18.2 and 11.2 mm
respectively across eight matched estimates each. None of the four
attempts measured localization during loaded transit.

The [observer](../../../../scripts/observe_fetch_localization.py) replays
the four raw JSONL streams on the SSD. It reproduced all 36 matched
samples and the approach statistics. A phase label is the most recently
received task stage. Ground truth is interpolated at the AMCL timestamp
with shortest-angle yaw and a maximum bracketing gap of 150 ms.

### December 21 PyBullet Navigation

The PyBullet F100 Navigation profile now uses contact friction anchors
on the 60 passive rollers. These resist creep while the arm moves.
The roller axles remain free. The timer, 455 mm pickup distance, contact
requirements, loaded DWB limits and 5 mm dock tolerance match the second
pair above.

The [walled-room GUI delivery](pybullet-room-walled3-2026-12-21.json)
completed in 493.51 s. Projected shift at the tool was 0.45 mm before
descent. The arm lifted the block 46.4 mm and both costmaps accepted the
loaded footprint. The controller canceled its Nav2 goal near the standoff,
waited for the action to terminate and took over for direct docking.
Maximum carry drift was 11.0 mm. The release remained stable while the
base backed away. The block pose came from the simulator.

AMCL was 19.6 mm from ground truth at the last scan before handoff.
The base moved another 0.6 mm before stopping. Comparing the estimate
with that stop gave 19.8 mm. The remaining distance to the Nav2 goal
was 103.3 mm, a different measurement. The final dock used simulator
odometry. The launch started from `1dd70396` plus the recorded source
changes. The pickup and contact changes are committed in `246f9cb8`.

The [open-room GUI delivery](pybullet-room-open3-2026-12-21.json) also
completed with the same drive, gripper, timer and docking settings.
Both used the default AMCL parameters, simulator poses for the object
and the same block and tables. Each row represents one complete run.
The two GUI builds differ in feedback shown on failed approaches.

| Room | Median returns during carry | Matched carry samples | Median carry error | AMCL error at handoff scan | Travel from scan to stop | Lift | Duration |
|---|---:|---:|---:|---:|---:|---:|---:|
| Open | 166 / 640 | 27 | 128.7 mm | 128.7 mm | 0.3 mm | 46.7 mm | 488.67 s |
| Walled | 640 / 640 | 26 | 17.6 mm | 19.6 mm | 0.6 mm | 46.4 mm | 493.51 s |

The open-room offset was already present at scan time. The short delay
while the base stopped explains little of the difference. Use the walled
room to start learning the task. Use the open room to study how the
filter behaves with sparse landmarks. Both runs used simulator odometry
for direct docking and measured zero release shift at recorded precision.

### Overhead pickup in PyBullet

[First Navigation attempt](pybullet-room-walled4-2026-12-21.json) on
`mobile_fetch_lab_f100_walled`, revision `c9977f81`. The fitted centre
from three RGB-D samples matched the simulator centre to the recorded
0.1 mm precision. The optical frame was `workcell_rgbd_optical_frame`.
The base had moved during the arm approach. The planner reused the
camera estimate and updated the base transform once. The closing check
accepted 0.143 N on the left pad and 4.773 N on the right. Lift reached
39.0 mm of the 50 mm request and the task stopped before transit.

The PyBullet F100 profile now requires at least 1 N on **each** pad
through three distinct contact samples before lifting. The earlier
successful open and walled runs ended closure with at least 1.92 N and
2.57 N respectively. This is a simulator setting. The existing carry,
stability and lift requirements are unchanged. The GUI's optional
preview received a live 260 × 195 view of the pickup table during the
lift and unsubscribed on close. A visible image alone does not establish
a successful grasp.

The [camera-guided delivery](pybullet-room-walled5-2026-12-21.json)
on revision `506396de` completed in 518.96 s with the new preload check.
The three overhead frames agreed at the recorded precision. The fit
reported a 7.6 mm position uncertainty bound. The planner reused this
estimate after base motion required one replan. Projected tool shift
dropped from 10.12 to 0.16 mm. At closure the pad loads were 4.97 N and
5.84 N. The block rose 47.0 mm and stayed within 10.8 mm of its initial
offset from the base during transit.

Both costmaps confirmed the loaded footprint. The Nav2 leg ran for
92.8 s before the requested handoff. The matched AMCL error was 11.3 mm
and subsequent travel to the stop was 7.1 mm. After direct docking and
release the base backed away 0.576 m. The block stayed on the table with
zero recorded shift or rotation. The camera supplied the pickup pose.
Table selection, standoffs, direct docking and verification still used
simulator feedback. This records one successful camera run in the walled
room. Open-room camera delivery and repeatability remain unmeasured.

### Overhead pickup in MuJoCo

On December 21, the experimental Pro630 + F100 used three overhead
RGB-D frames after docking to plan each pickup. The open and walled
Navigation runs used the local dual-camera changes on `2b8510d8`.
The receipts list the source hashes, including the installed bridge.
Each captured one matching timestamp for RGB, depth and intrinsics from
both cameras. The onboard frame was `oakd_rgb_camera_optical_frame` and
the table frame was `workcell_rgbd_optical_frame`. The two images had
different hashes. Only the table camera used the pickup detector.

| Navigation room | Task time | Lift | Median lidar hits during carry | Median AMCL position error during carry | Handoff error |
|---|---:|---:|---:|---:|---:|
| [Walled](mujoco-rgbd-nav-walled1-2026-12-21.json) | 234.18 s | 46.7 mm | 640/640 | 16.6 mm (27 estimates) | 4.9 mm |
| [Open](mujoco-rgbd-nav-open1-2026-12-21.json) | 221.08 s | 46.7 mm | 162/640 | 107.6 mm (24 estimates) | 123.0 mm |

These are individual GUI fetches using the original likelihood field
settings. Task times come from the controller result. Both costmaps
acknowledged the payload, Nav2 handed over to direct docking and the
block remained on the table during withdrawal. The base moved only
0.3 and 0.4 mm respectively between the handoff scan and stopping.
The successful open-room delivery depended on simulator feedback for
final alignment. The camera supplies the block pose at pickup only.

The [walled Display run](mujoco-rgbd-display-walled1-2026-12-21.json)
on `e28bf392` used the same camera changes. The controller completed
the direct route in 198.88 s, lifted the block 46.7 mm and measured
no shift during withdrawal. Display skips Nav2 and AMCL.

#### Open-room laser model

The open room contains two solid tables. A likelihood field can award
a high score to a lidar endpoint anywhere inside an occupied table.
The new room profile instead compares measured ranges with the first
obstacle along each beam. It also narrows the hit spread to 60 mm,
samples up to 96 beams and updates after 40 mm or 0.05 radians of
motion. The robot's omnidirectional motion model is unchanged.

The [open-room rerun](mujoco-rgbd-nav-open2-2026-12-21.json) on
`e28bf392` with the local changes completed in 228.36 s. The running
AMCL node confirmed the profile. Median carry error was 11.1 mm
across 56 matched estimates, with a 39.1 mm maximum and 165/640
median returns. Handoff error was 6.2 mm. The robot lifted the block
46.5 mm and withdrew after placement. This comparison covers one
run per configuration, with different trajectories and update rates.
It does not isolate the effect of any single parameter.

The [first PyBullet open-room camera request](pybullet-rgbd-nav-open6-2026-12-21.json)
with this calibration stopped before driving. The GUI had allowed a
request while the free-object feedback was aging. The controller
rejected the stale pose. The idle readiness check now requires an
object sample within half of the one-second deadline to leave time
for GUI delivery. The planner still checks freshness on receipt.

The [next PyBullet attempt](pybullet-rgbd-nav-open7-2026-12-21.json)
started driving and stopped after 2.82 s with stale block feedback.
The spawner gated free-object reports at 100 ms of simulator time.
The F100 pickup scenes now publish fresh poses on every odometry tick.
The controller's one-second wall-clock deadline is unchanged.

The [next open-room run](pybullet-rgbd-nav-open8-2026-12-21.json)
with this change started on `b70bda17`. Over the first 69.7 s of
observations the passive subscriber received 712 block poses and 713
odometry samples. The longest gap between block poses was 718 ms.
Pickup used three frames and the block rose 46.0 mm. The median
carry error was 12.3 mm across 49 matched AMCL samples, with 6.5 mm
at handoff. The three recorded panel readings agreed with independent
odometry interpolation within 0.05 mm.

The task stopped during direct docking, before placement. The final
trace reported zero left pad force, 2.75 N elsewhere on the left
jaw and 2.52 N on the right pad. The controller retained the loaded
footprint. The two-second acceleration ramp for direct loaded driving
had used wall time, so it could run faster than intended in a slow
simulation. The follow-up uses simulation time for the ramp on the
steady-timer Nav2 workflow. Stops and the pad-loss limit are unchanged.

#### PyBullet open-room delivery

The [rerun on 5890a518](pybullet-rgbd-nav-open9-2026-12-21.json)
completed pickup, loaded transit, direct docking, placement and
withdrawal in 511.91 s. The controller used the two-second ramp in
simulation time and a speed scale of 0.5. Three overhead frames
supplied the pickup estimate. The block rose 46.8 mm. Both costmaps
acknowledged the payload. Over 72 matched carry estimates the median
AMCL error was 5.4 mm and the maximum was 14.0 mm. The median lidar
return count was 166/640. Handoff error was 8.0 mm and the base moved
another 6.4 mm from scan to stop. Peak release shift during withdrawal
was 0.00 mm and 0.01° at GUI precision.

This is one delivery with the revised controller. The starting grasp
and path varied across attempts. It does not establish repeatability
or prove the ramp alone prevented contact loss.

### Overhead pickup in Isaac

The [first open-room Display attempt](isaac-rgbd-display-open1-2026-12-21.json)
on `e69ccc79` received three pickup frames. The estimate was 0.9 mm
from the simulated block centre with 1.7 mm spread. The left pad
reported zero load at closure timeout, while the right reported
3.787 N. The controller stopped before lift. The recorded render
product named `robot_lab_wrist_rgbd` occupies the second Isaac camera
slot. Its fixed world mount publishes as the overhead camera on ROS.

The next controller revision uses the camera estimate for both the
original grasp and any alignment correction. It compares the measured
tool position with that same estimate before closing. Support and
payload checks still use the simulator. The collision planner uses
the camera pose when checking the corrected approach and lift.

The [open-room Display retry](isaac-rgbd-display-open2-2026-12-21.json)
on `e057ce19` finished in 1,029.18 s. Three overhead frames had
1.2 mm spread. The tool started 6.66 mm from the estimated centre.
The arm lifted the open jaws, shifted and descended again, leaving
1.02 mm error against a 1.25 mm tolerance. The pads measured 3.40 N
and 1.62 N at closure. The block rose 47.4 mm and moved at most
16.8 mm relative to the base during direct carry. It landed inside
the delivery support and showed no movement at the recorded precision
during withdrawal. This was one Display run on the open fixture.
Isaac Nav2 and camera pickup in the walled room remain unverified.

### Reproduce the workcell drive check

Use an idle Jetson with the Harmonic controller provisioned, the ROS
workspace built and sourced, and a private ROS domain. This launches
only the simulation. The checker waits for the Harmonic F100 control
node, the arm and both odometry streams before it publishes on
`/key_vel`. The two four-second motions use the chassis clock.
The trace includes the stop interval and all sampled block positions.
Both `lateral_at_release_m` (11 s) and `lateral_y_m` (12 s) must exceed
0.15 m. The checker separately integrates measured wheel rotations from
`/joint_states`. Its ideal travel estimate helps identify slip. Only chassis
and block odometry determine the travel result. From 13 to 25 s a
0.15 rad/s in-place turn targets 1.8 rad. The measured turn must fall
between 1.571 and 2.029 rad, with less than 40 mm of translation and
0.04 rad of rotation over the last second of the two-second stop. Check
`translation_passed` and `turn.passed` separately.

```bash
source scripts/ssd_env.sh
out="$ROBOT_LAB_RUNTIME_ROOT/f100-drive-$(date +%s)"
mkdir -p "$out"
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=175 ROBOT_LAB_F100_EXPERIMENT_HZ=1000 \
  python3 scripts/run_with_launch.py --log "$out/launch.log" --warmup 6 --timeout 230 \
  --launch "mode:=display robot_model:=asset_elephant_myagv_pro_pro630_f100 simulator:=gazebo map_name:=mobile_fetch_lab_f100 perception:=none allow_experimental_assets:=true" \
  -- python3 scripts/check_f100_workcell_drive.py > "$out/report.json"
```

The normal Display profile uses 1000 Hz. The experimental setting is
specific to the Harmonic F100 launch. It accepts 400, 500, 1000 or
2000 Hz, each an integer multiple of the 100 Hz wheel controller rate.
Inspect `physics_hz` and the staged world hash in the launch session.
A drive result alone cannot establish that the gripper can still
lift, transport and release the block with a different timestep.

## Live flange planning and CAD pads

Both variants completed one **Plan pose → Execute plan** move in the normal
MuJoCo GUI on `nav_empty`. The tests used **Position only** and judged the
measured flange endpoint.

| Variant | Measured move | Endpoint error | Receipt |
|---|---:|---:|---|
| Bare Pro630 | 8.34 mm | 0.115 mm | [GUI report](gui-flange-bare-result.json) |
| Pro630 + F100 | 8.42 mm | 0.032 mm | [GUI report](gui-flange-f100-result.json) |

The collision planner now records the deepest resting contact for each
collider pair. It continues to reject new or deeper penetration. These
profiles use 20% of the generic planned slew limit. An earlier F100 move
was interrupted by the snapshot guard. [Interrupted run](gui-flange-interruption.json).

The current F100 derives the mount and finger hulls and separate pads from
the pinned jaw CAD. The calibration samples the inner pad separation at 41
shaft angles. The nominal grasp frame is centred between the pads at
0.35 rad, where the calculated gap is 40.6 mm. **Set opening (mm)** uses the
same interpolation as the estimated jaw readout. Grasp, transport and
other F100 backends remain open. In the live `nav_empty` GUI the 54 mm
command settled at a shaft angle of 0.4627364 rad, corresponding to an
estimated 54.0000 mm opening. [GUI opening report](gui-calibrated-opening-result.json).

An isolated loaded fixture lost its block on full closure. A metered
closure reached bilateral pad contact in 226 of 250 sampled physics
steps at the end of the close stage. When the fixture rose 44.2 mm,
the loose block stayed on its support. [Full closure](initial-cad-pad-load-bench.jsonl) · [metered closure](metered-pad-closure-bench.jsonl).

The live articulation state now reports pad normal load by free object
name, and the Gripper panel shows the two readings. The force reader passed
a compiled MuJoCo fixture with both pads acting on one free box and a
second free box touching only the floor. These readings support future
custody checks for the selected payload.

## Experimental short-block fetch

The `mobile_fetch_lab_f100` map variant retains the original tables and
floor. The 40 g block is 90 mm tall and sits 60 mm inside the pickup edge.
The private MuJoCo scene finds an open, approach, descend, close and lift
path at the 0.47 m standoff. This establishes kinematic feasibility.
The first GUI attempt refused to start after private model import made
its cached odometry stale. The pick/place node now compiles the private
model during startup before subscribing. The GUI waits for the feedback
the node needs before enabling the fetch button.
[Private planner output](short-block-private-plan.txt).

The next GUI trial docked and reached closure before it was interrupted
when a second simulator qualification started. A separate trial then
docked at `[0.8836, 0.0]` m, descended and closed. The block shifted
about 38 mm sideways during closing. Both measured pad loads were zero
when the controller stopped it before lift. This is a retained failed
fetch. The candidate now meters the jaw reference at 0.10 rad/s during
automated closing. Direct Open and Close use their existing limits.
[Interrupted run](gui-fetch-interrupted.json) · [Closure result](gui-fetch-stopped-at-closure.json).

The metered configuration reached the close stage through the normal GUI.
Another qualification started on the Jetson, so this trial ended during
closure. The owned launch exited with code 0. The metered configuration's
loaded lift and transport were measured in the later trials below.
[Metered trial](gui-metered-fetch-interrupted.json).

## Loaded custody and transport, November 21

Three subsequent runs used the normal GUI in MuJoCo Display. The first
metered run kept the block near its starting pose, but the jaw could not
meet the angular settling threshold. The next run used three fresh
bilateral force samples and a 3 mm block stability window to admit the
lift. The block still stayed on the table.

An isolated top-down fixture with the same CAD linkage tested effective
transmission inertia as a MuJoCo tuning parameter. Adding 0.003 kg·m² at
the shaft and 0.00015 kg·m² at each follower lifted the 40 g block by
43.54 mm with both pads in contact for 250 of 250 lift-hold samples.
Peak shaft effort was 0.293 Nm within the existing 0.8 Nm limit. The values
are Lab simulation tuning. [Bench sweep](cad-topdown-inertia-sweep.jsonl).

The full robot with that tuning lifted the block 46.3 mm unsupported.
Drift during the lift hold was 0.4 mm, with roughly 2.43 N on each pad.
It completed the straight carry leg to the drop table with a maximum
19.1 mm payload drift in the base frame. The place planner then rejected
the measured arrival pose with `no IK above the support`. The owned
launch exited cleanly. This run establishes loaded pickup and carry on
this fixture. Supported release remains open.
[GUI measurements, exact commands and terminal samples](gui-fetch-custody-2026-11-21.json).

The next GUI run shortened the place standoff from 470 to 445 mm. The
same block lifted 46.3 mm and reached that dock. The solver found IK over
the table, then rejected a contact with the rigid jaw behind the right pad.
Replaying its observed arm, jaw and object poses reproduced the collision.
The new planner uses the measured jaw geometry and preserves the initial
contact depth only for that held object against the pad-bearing links. Any
new or deeper contact still rejects a path. The private replay then planned
all four place stages, including retreat. This establishes placement
feasibility from that sample. [Planner replay](loaded-place-replay.txt).

A fixed-base MuJoCo physics replay initialized the loaded arm at that
recorded dock with a free 40 g block, then executed the planned path with
the same bounded actuators and transmission inertia. The pads retained
load above the support, unloaded on opening, and the block stayed fully
on the table after retreat. Final measured support height error was
0.11 mm. The initial loaded state came from run 8. This test qualifies
the place motion from that fixture and leaves the continuous GUI mission
as a separate check.
[Physical placement samples](loaded-place-physical-fixture.jsonl).

PyBullet now has a matching normal-force reader for named URDF pads. It
transforms Bullet's link-level contact points into the source collision
geometry so a contact on the same link outside the pad stays excluded.
This implementation has a focused regression test. In a fixed-base Bullet
fixture, the source linkage reached 1.0 rad open, 0.0 rad closed, and the
54 mm aperture reference within 0.000017 rad of each target. Maximum
follower skew during travel was 0.000399 rad. PyBullet Display is exposed
with experimental workflows enabled. Loaded Bullet missions remain open.
[Fixed-base travel samples](bullet-f100-fixed-base-travel.jsonl).

A normal PyBullet Display launch reached the arm page and accepted the
Open button request. A separate simulator qualification started during the
screen, so the owned launch was stopped. The qualifier reported an open
timeout and the launch exited cleanly. The fixed-base run had already measured full travel. [Interrupted GUI screen](bullet-gui-interrupted.json).

An uninterrupted repeat quantified the failure. The jaw held partway
open after a GUI feedback gap, and the control lease expired. PyBullet now
renders RGB-D only when an image consumer is present. Calibration-only
subscribers still get CameraInfo. With this change, a normal GUI run on
`nav_empty` reached both presets with all five followers within 0.000084
rad of the shaft. The measured 54 mm request yielded 53.997 mm. The owned
launch exited cleanly. The badge checks these measurements against the
selected model identity and applies to the unloaded Display control screen.
[Feedback-hold trial](bullet-gui-feedback-hold.json) · [Measured PyBullet GUI presets](bullet-gui-gripper-confirmed.json).

The normal PyBullet short-block fetch docked and descended to the pickup.
The block moved 18.8 mm during closure. Across 51 close-stage samples, the
left pad stayed at zero, the right pad peaked at 1.14 N, and the largest
follower error reached 0.089 rad. The task timed out before attempting
lift. Friction anchors now apply to the links carrying the actual pads.
Timeouts report the measured pad loads and follower error. The solver
iteration setting remains a private candidate for the loaded retry.
[Loaded Bullet trial](bullet-gui-loaded-closure-timeout.json).

In the last measured close sample, the source CAD replay showed the
left pad 7.2 mm away from the shifted block and the right pad 3.4 mm away.
The experimental recovery opens the hand, checks a vertical retreat and
plans again from the latest collision pose. It can do this once when the
object is still supported and has shifted 5–50 mm. Camera-only grasps keep
their original perception binding. A replay of the failed Bullet state
found an open, retract, approach and lift plan. Live recovery remains open.
[Measured-pose planning replay](bullet-grasp-reapproach-plan.json).

The next PyBullet trial stopped 23.6 mm from its pickup dock and 0.053 rad
from the intended heading. The private arm planner could not reach the
grasp from that pose. Replay of the same object planned a pickup at the
declared dock. The optional holonomic correction uses bounded translation
and yaw near the target and checks the actual settled pose before starting
the arm.
[Dock observation and planning replay](bullet-gui-dock-off-target.json).

The precision-docking trial settled 7.6 mm away after four recaptures.
The first closure observed both pads with at least 0.1 N in 34/51 samples.
All 34 exceeded the 0.01 rad follower tolerance. Opening and retracting
then moved the cube another 17.9 mm, so the retry uses fresh stable samples
from after the retract before it rebuilds the arm plan. The updated retry
still needs a physical mission.
[PyBullet measured trial](bullet-gui-precision-dock-grasp.json).

A fixed-base PyBullet replay at the measured closure pose swept six gear
ERP and solver iteration combinations. Three cases reported bilateral pad
load. The smallest maximum follower error among those cases was 0.051 rad,
above the 0.01 rad limit. The measured production settings remain in place.
[Fixed-base solver sweep](bullet-loaded-solver-sweep.json).

Adding the already declared transmission inertia to Bullet's link inertia
as an isotropic approximation, with 100 solver iterations, four non-contact
iterations and gear ERP 0.35, produced bilateral loads in all 19 steady
samples. The maximum follower error was 0.00045 rad. This was a fixed-base
replay at the measured mobile pickup pose, with the same single 0.8 N m
motor. The private portable profile can apply those settings for a GUI run.
[Fixed-base transmission sweep](bullet-loaded-transmission-sweep.json) ·
[Bullet inertia API](https://github.com/bulletphysics/bullet3/blob/master/examples/SharedMemory/grpc/proto/pybullet.proto).

The first normal GUI run with those settings stopped above the block. The
pregrasp replan reduced projected tool drift from 17.63 mm to 4.97 mm, with
no measurable payload motion. The second estimate remained outside the 4 mm
descent tolerance. The experimental check now permits one additional replan
when the measured drift improves by at least 2 mm.
[Mobile retry](bullet-gui-reanchor-drift.json).

An Isaac Sim 6.0.1 loaded trial reached the block in the same world. Its
right pad peaked at 5.89 N and its left pad recorded zero in all 46 closure
samples. The largest sampled follower error was 0.0082 rad. The run
stopped at closure before lift.
[Isaac measured trial](isaac-gui-loaded-closure-timeout.json).

New Isaac traces report loads on other distal jaw surfaces separately
from the named pads. This shows whether the source jaw hull reached the
block before the pad. Only bilateral load on the named pads can authorize lift.

The base shifted 0.0091 rad in yaw between docking and the steady grip
phase. A replay at the measured tool reach projects about 4 mm of position
error. The optional pregrasp check waits for a stopped base, fresh object
pose, and original pickup support. It allows up to two replans before
descent, with a measured improvement required for the second correction.

### Complete GUI fetch

Run 11 used the normal GUI on `mobile_fetch_lab_f100` with MuJoCo Display
and experimental workflows enabled. The F100 picked up the free 40 g block,
carried it to `drop_table`, released it on the support, withdrew the arm
and backed the base away. The owned launch exited with code 0.

| Measurement | Run 11 |
|---|---:|
| Unsupported lift | 46.3 mm |
| Payload drift during the lift hold | 0.5 mm |
| Maximum payload drift during straight carry | 19.1 mm |
| Final supported height error | −0.1 mm |
| Block movement during final rest check | 0.0 mm at reported precision |
| Base clearance after release | 0.572 m |
| Total task wall time | 170.24 s |

The result covers the short-block map with straight transport. The exact
GUI command, model hash, stage timings, pad forces, final poses and
termination are in [run 11](gui-fetch-custody-2026-11-21.json). The full
trace and screenshots are on SSD under `gui-fetch-11/` in the run directory.
The GUI records this Display measurement when the installed model hash
matches the receipt and its measured lift, custody, release and clearance
pass the recorded screen checks.

### Navigation follow-up

The first uninterrupted Navigation trial reached the pickup, lifted the
block 42.9 mm, and got the loaded footprint acknowledged by both local and
global costmaps. It stopped just after entering Nav2 transit when the held
arm's motion registered in the base interlock. The prior controller treated
that transient as an unconditional failure. The new path keeps the exact
Nav2 goal owned through a held-arm pause and leaves velocity inhibition to
the simulator. Active arm commands, coupling disagreement and lost payload
or footprint feedback still stop the task. The F100 Nav2 overlay uses the
source base outline, with inflation above the measured loaded inscribed
radius and DWB rates bounded for the payload workflow. The DWB footprint
critic checks each sampled pose against the active polygon.
[First Navigation trial](nav-gui-held-interlock.json) · [Nav2 footprint critic](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/trajectory_critics/obstacle_footprint/).

The next Navigation trial retained both pad contacts through its 240 s
carry timeout. The loaded base reached `(0.625, 0.627)` m and 1,377 of 2,238
drive ticks were held by the interlock. The running DWB server reported
generic limits of 0.30 m/s for planar and lateral speed. The launch now
passes explicitly declared mecanum DWB limits as ROS parameter overrides.
An isolated Nav2 launch with static frame transforms returned the intended
0.15 m/s planar cap, 0.10 m/s lateral cap, and 0.20 m/s² lateral acceleration.
A normal GUI retry observed those same limits in the running controller
and a 0.10 m/s lateral command during loaded transit. The operator stopped
the retry when another qualification started. Nav2 arrival and release
remain unmeasured with the corrected limits.
[Carry timeout](nav-gui-transit-timeout.json) · [Effective DWB limits](f100-dwb-effective-limits.json) · [Live loaded transit observation](nav-gui-live-limits-interrupted.json).

The uninterrupted run with the declared limits lifted the block 42.7 mm.
Both costmaps acknowledged the footprint. Both pads still measured about
2.43 N after 240 s of carry, at base position `(0.389, 0.644)` m. The
interlock held 1,554 of 2,403 drive ticks. In the sampled held-arm
intervals, shoulder yaw moved up to 0.0131 rad within 0.25 wall seconds.
Every other joint stayed below 0.0019 rad in the same sample windows.
At the observed carry pose, the compiled inertia gives estimated critical
damping of 11.1–17.9 N·m·s/rad under free-to-locked joint assumptions.
The MuJoCo Navigation profile now uses 12 N·m·s/rad at the existing
shoulder servo, within its original 5 N·m effort cap.
[Uninterrupted GUI timeout](nav-gui-declared-limits-timeout.json) · [Joint trace summary and inertia calculation](f100-shoulder-motion.json).

### Complete GUI Navigation fetch

The normal MuJoCo Navigation GUI completed the 40 g short-block fetch in
218.17 s on `mobile_fetch_lab_f100`. The live plant reported the revised
shoulder damping and the 5 N·m effort cap. The block rose 46.4 mm, held
within 0.3 mm during the lift check, and reached both costmaps with about
2.44 N on each pad. The loaded Nav2 action ran for 142.49 s. AMCL reached
the handoff radius and the task waited for that action's terminal
cancellation and a measured base stop. The remaining docking leg used
simulator odometry. Truth was 0.170 m from the run-up target at handoff.
Maximum payload drift during carry was 21.9 mm. The arm released the block
fully on the table, 0.1 mm from the expected support height. The base backed
away 0.576 m and the launch exited with code 0.
[Measured GUI Navigation receipt](nav-gui-fetch-confirmed.json).

### Isaac joint authoring

The Isaac bridge forwards passive mechanical couplings separately from
powered joints. The runtime authors a PhysX mimic constraint on each
follower's imported rotary axis, disables the imported follower drive and
excludes followers from driven targets and effort commands. The installed
Isaac 6.0.1 USD schema fixture verified five relationships across mixed
joint axes, a single 0.8 Nm shaft drive and zero follower drive effort.
The pad observer matches each imported collider against the source pad's
jaw-relative bounds. It reports the normal impulse from that collider
against each named free object, divided by the simulation step. The USD
fixture identified both pads among unrelated hull colliders and the
receiver test separated pad, object and tangential force contributions.
The fixtures and exported stage are on SSD in the F100 run directory.
[PhysX mimic joints](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/dev_guide/rigid_bodies_articulations/articulations.html#articulation-mimic-joints) · [PhysX contact reports](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/extensions/runtime/source/omni.physx/docs/dev_guide/contact_reports.html).

A private normal GUI launch on `nav_empty` imported all five passive
followers and published measured joint feedback for the matching F100.
The bridge sent an empty pad-contact object with no sensor sample and the
GUI rejected it as incomplete. The bridge now omits unavailable samples.
The loaded workflow still waits for measured pad feedback before motion.
[GUI readiness observation](isaac-gui-unavailable-pad-feedback.json).

The exported stage from that actual F100 launch contains two distinct,
matching collision pads. Running the observer's pad lookup against the
export matched both source names. The lookup checks collider identity.
The normal-force measurements still require a loaded run.
[Imported pad identities](isaac-imported-pad-identities.json).

After the feedback fix, the normal GUI on Isaac 6.0.1 and `nav_empty`
reached Open and Close with all five followers within 0.000109 rad of the
shaft. A 54 mm request measured 53.995 mm and the launch exited cleanly.
The installed GUI uses this receipt for Isaac Display. Loaded grasp,
carry and release remain pending.
[Measured Isaac GUI presets](isaac-gui-gripper-confirmed.json).

## Source and retained diagnostics

The bare arm and its wheel/arm measurements use the existing source pin.
The initial F100 mount, collision meshes and linkage came from the vendor Pro630
Gazebo description at `b8176c264e583b073e1c4293c2edb1241b20e1aa`. Three
follower joint coordinates reverse sign with their axes to preserve the
same spatial linkage in the shared positive-ratio contract. One MuJoCo
position actuator drives the five passive equality joints. Lab caps are
0.8 Nm and 0.5 rad/s. The vendor package declares BSD and the mesh package
contains the BSD-2-Clause license. [Vendor source](https://github.com/elephantrobotics/mycobot_ros2/tree/b8176c264e583b073e1c4293c2edb1241b20e1aa/mycobot_pro/mycobotpro630_gazeboros2).

The initial fixed-base jaw bench reached its targets but showed 0.267 rad
maximum follower error with the default soft constraint. With the final
coupling, the bench targets 0.8 and 0.05 rad both settled to the printed
precision, with 0.00552 rad maximum follower error during motion and
0.240 Nm peak motor effort. The first GUI trial reached model import and
was stopped after the launch rejected the optional planner channel list.
The later launch gate accepts that list and validates it in the planner.
GUI cleanup also keeps ownership when publishing neutral fails after ROS
context shutdown.

79 focused source and GUI checks and two targeted shutdown checks passed.
The contact, aperture, planner and GUI follow-up passed 36 focused checks
and built successfully. Provisioning logs, the bench probes, screenshots and
failed and passing launch outputs are on SSD under
`$ROBOT_LAB_RUNTIME_ROOT/pro630-gripper-20261120/`.

## Reproduce the GUI gripper screen

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source scripts/ssd_env.sh
export ROS_DOMAIN_ID=143
export IGN_PARTITION=robot_lab_pro630_f100_gui_2 GZ_PARTITION=robot_lab_pro630_f100_gui_2
xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py \
  --robot asset_elephant_myagv_pro_pro630_f100 --simulator mujoco \
  --map nav_empty --gripper-presets --output "$ROBOT_LAB_RUNTIME_ROOT/pro630-f100-repeat"
```

## Isaac live fetch after the takeover (Claude, November 22)

Codex's private Isaac qualification repeated with `claude-isaac-align-run.sh`:
- a private runtime with the three profile opt-ins (`isaac_rgbd_on_demand`,
  `align_live_grasp`, `reanchor_before_descent`);
- the F100 IK on its exact rotation step;
- the bounded alignment change of ddeb3c85.

| Run | Dock (x, yaw) | Result |
|---|---|---|
| `claude-isaac-align-1252` | 0.8823, +0.019 → reanchored 0.8775, +0.028 | reanchor replan: no IK above the object / along the descent |
| `claude-isaac-align-1301` | 0.8805, +0.024 → 0.8766, +0.020 | the same |
| `claude-isaac-dock5mm-1307` (5 mm dock tolerance) | 0.8867, +0.020 → 0.8838, +0.011 | replan, live alignment (6.6 mm, one correction) and `down_to_grasp` passed. `align_grasp` timed out: joint 4 at 0.0113 rad, against the 0.01 rad settle tolerance |

Codex's 07:38 run docked at 0.8836 and reanchored at 0.8830, inside 5 mm;
its replan succeeded. Docking 9–13 mm short left the descent without IK, so
the profile now docks to 5 mm (`dock_position_tolerance: 0.005`, the lowest
value the executor accepts).

The next blocker is the `align_grasp` settle: one arm joint 1.3 mrad over
its tolerance while the measured alignment holds. Closure, lift, carry and
place remain unmeasured live.

### Alignment, closure and carry (Claude, November 22, later)

The runs below use the 5 mm dock profile. Each change was measured on the
next run (`claude-isaac-dock5mm-<time>.json`, with `-task.json` task
records):

| Run | Change before it | Furthest stage | Result |
|---|---|---|---|
| 1307 | 5 mm dock | `align_grasp` | joint 4 0.0113 rad over the 0.01 settle while the arm rested still; the block had moved 2.5 mm sideways with 0 N on the sensed pads and jaws |
| 1315 | the lateral correction rises by the approach height, shifts and descends | `down_to_grasp` | open-jaw settle timeout (all arm joints in tolerance) |
| 1321 | open-jaw 5 mrad settle in `above_object` / `down_to_grasp` | `down_to_grasp` | no IK for the 60 mm rise |
| 1327 | lateral move kept when the raised path has no IK | `align_grasp` | lateral fallback; joint 4 0.0122 rad |
| **1333** | 25 mm rise; a stopped arm within 0.02 rad settles `align_grasp` | **`carry`** | raised alignment, residual **1.05 mm**; **closure with both pads loaded (2.77 / 4.34 N); lift 40.3 mm, 0.1 mm hold drift**; carry with steady 2.7 N on both pads; drive timed out on the **wall** clock at 0.58 m back and 1.10 of 1.57 rad turned (Isaac at about 4 % of real time) |
| 1346 | drive phases on the simulation clock; qualifier `--task-timeout` 2000 s | approach | articulation state stale (not repeated) |
| 1351 | (retry) | `down_to_grasp` | joint 4 at the 0.0100 rad edge |
| 1358 | stopped-arm settle in all open-jaw approach stages | `align_grasp` | corrections 6.6 → 3.2 → 2.3 mm; the second improved by less than 1 mm |
| 1404 | three corrections, 0.5 mm minimum improvement | `align_grasp` | 6.2 → 3.2 → 2.1 → 2.4 mm |
| 1410 | a residual up to 3 mm accepted once corrections stop improving | `close` | accepted 2.69 mm; **one-sided closure** (5.15 N left, 0 N right), as in Codex's run; this acceptance was **reverted** |

Kept in code: the raised 25 mm alignment with its lateral fallback, the
open-jaw and stopped-arm settle rules for the open-jaw approach stages,
three corrections at 0.5 mm minimum improvement with the 2 mm tolerance
unchanged, and drive phases on the simulation clock.

**State.** Run 1333 is the first Isaac F100 run with a bilateral closure
and a lift. The remaining blockers:
- alignment levels off at about 2–3 mm in most runs, and a residual above
  about 1 mm gives a one-sided closure;
- the loaded carry to the drop table has not yet completed: it is slow at
  Isaac's real-time factor, and its earlier failure was the wall-clock
  limit;
- place has not been reached.


## Overhead pickup in Gazebo Harmonic

Run the experimental F100 in **Gazebo → Display** with the short-block
room. The isolated Harmonic server needs one Sensors system. Loading the
URDF's Fortress alias and the world renderer together caused an Ogre
duplicate datablock exception on the first attempt. Only the staged
robot loses the duplicate plugin.

The [next run](gazebo-rgbd-display-open2-2026-12-21.json) reached
the table, then rejected 23 frames in 30 seconds. The rendered lid at
the optical centre was RGB (207, 107, 93), HSV (4, 140, 207) in OpenCV.
The shared saturation threshold was 150. With the Gazebo threshold of
110, replaying the docked frame fitted 576 top points, a 39.41 mm square
and a centre at (1.36, 0, 0.545) m. The 40 mm size and depth checks
remain in force. Raw diagnostics are on the SSD under
`f100-harmonic-camera-20261221` in the Robot Lab runtime directory.

The [color-filter retry](gazebo-rgbd-display-open3-2026-12-21.json)
accepted three frames and aligned the tool to 0.32 mm. The right pad
loaded first. With the shaft stalled near 0.51 rad the controller kept
requesting 0.312 rad. Both pads eventually loaded, but the follower
error was 0.0179 rad at timeout and the coupling interlock blocked lift.
The next version caps shaft command lead at 0.026 rad while metering
the close and takes up free travel faster above 0.62 rad. The 0.01 rad
follower limit and the independent bilateral load checks stay in place.

[The fourth attempt](gazebo-rgbd-display-open4-2026-12-21.json)
stopped before closure. The initial error was 6.51 mm. After two raised
corrections it fell to 2.22 mm then increased to 3.11 mm. The flange
crossed the target while the mount was still moving. Harmonic now waits
at least one simulated second and checks five fresh samples after the
move. The controller still rejects a non-improving correction and retains
the 1.25 mm alignment tolerance.

[Open-room Display delivery](gazebo-rgbd-display-open5-2026-12-21.json),
base revision `7d37f0cb` with the local settling change. The isolated
Harmonic server ran Bullet Featherstone at a 1 ms step. Three overhead
frames located the block. The correction reduced tool error from 5.28
to 0.53 mm. The jaws lifted the block 45.2 mm with 1.01 N and 1.00 N
on the two pads. Maximum relative payload movement during travel was
17.1 mm. The robot placed the block, opened the jaws and backed away.
Peak translation and rotation after release were both zero at the
recorded precision. The GUI reported 558.25 s for the task. This was
direct drive in Display on `mobile_fetch_lab_f100`, with simulation
feedback for the base and tool. The walled room is a separate trial.

## Laser docking in Navigation

[MuJoCo open room, December 21](mujoco-laser-nav-open1-2026-12-21.json).
The GUI used the experimental F100, Navigation, `mobile_fetch_lab_f100`,
RGB-D, `fetch_block` and `drop_table`. Base revision `9e3b45ab` plus the
local changes identified by the report's source hashes. The GUI finished
the task in 235.93 s. The block rose 46.5 mm. Both costmaps confirmed the
payload and the loaded Nav2 goal handed off to direct drive. At the last
matched localization scan the AMCL error was 6.0 mm. The released block
remained still through withdrawal at the resolution of the receipt.

| Stop | Unique fitted scans | Last face returns | Laser estimate vs simulator |
| --- | ---: | ---: | ---: |
| Pickup | 24 | 231 | 0.72 mm |
| Delivery | 32 | 162 | 2.44 mm |

The last column compares the stop estimate with the current simulator
pose, including scan delay. It is separate from target distance and AMCL
error. The laser drives the last 12 cm and confirms the stop. The
approach to that region, arm planning, safety checks and reverse travel
still depend on simulator feedback. The camera measured the pickup
block. This run did not independently sample the onboard image stream.
The [earlier dual-camera run](mujoco-rgbd-nav-open2-2026-12-21.json)
contains the simultaneous camera measurements for this configuration.

### Walled approach and reverse travel

[MuJoCo walled room](mujoco-laser-nav-walled1-2026-12-21.json),
revision `f268a96e`. The GUI used the same RGB-D Navigation request on
`mobile_fetch_lab_f100_walled`. With the extended controller the first
accepted scan came 0.6311 m from the pickup goal and 0.6492 m from
the delivery goal. The measured stationary estimates differed from
simulator positions by 3.61 and 2.40 mm, respectively. The 46.5 mm
lift, loaded Nav2 handoff, placement and withdrawal took 248.19 s.
AMCL error at the matched handoff scan was 36.6 mm. Peak block movement
after release was zero at the resolution of the receipt.

The reverse from pickup used 63 distinct fitted scans, and the reverse
after release used 37. The last fitted table edges spanned 0.990 m
and 0.989 m. See `carry_laser_backoff` and `clear_laser_backoff` for
the separate observations. The GUI controller still uses simulated base
feedback before it can acquire an edge and to check motion and clearance.

### PyBullet centerline dropout

[December 21](pybullet-laser-nav-open1-2026-12-21.json) and
[December 23](pybullet-laser-nav-open1-2026-12-23.json) were failed
open-room GUI fetches with the Pro630 F100, overhead RGB-D and Nav2.
Both stopped near the delivery table with the loaded footprint retained.
The second used the scanner from `6330fb31`, including 16 passes to
get beyond self-hits. Of 448 captured scans, 33 had an infinite return
at index 320 between two returns under 1.6 m. The final frames split
the face into beams 309–319 and 321–457. The complete-edge check
correctly refused to continue. The second receipt includes the SSD scan
file, binary format and checksum under `observer.scan_capture`.

For diagnosis we reconstructed the carry poses beyond y = 1 m from
`/odom/ground_truth` in PyBullet DIRECT. We used the launch profile's
full URDF, the last measured arm joints, a level base and both collision
tables. This approximates the motion. It cannot reproduce the live
roll, pitch and joint changes. Each entry counts rejected table fits.

| Recorded trajectory | Poses | Original rays, 4 passes | Original rays, 16 passes | Half-bin offset, 4 passes |
| --- | ---: | ---: | ---: | ---: |
| December 21 | 489 | 19 | 0 | 0 |
| December 23 | 730 | 42 | 0 | 0 |

The 16-pass result shows why reconstructed poses alone cannot establish
a fix. The F100 now keeps four passes and samples the centers of the
640 angular bins. This places two real rays around zero and publishes
the corresponding `angle_min` and `angle_max`. No gaps are filled and
the laser fitter still rejects an incomplete face. Replay scripts and
logs are under `$ROBOT_LAB_RUNTIME_ROOT/f100-laser-20261223/phase.{py,log}`.

### PyBullet localized delivery

[Open-room retry](pybullet-laser-nav-open2-2026-12-23.json), revision
`2453527e`. The GUI launched `asset_elephant_myagv_pro_pro630_f100` on
`mobile_fetch_lab_f100` in PyBullet Navigation with the overhead RGB-D
pickup. The run lasted 513.11 s. In 511 captured scans, index 320
never had an infinite return between two neighbors under 1.6 m.
The robot completed the mission without relaxing the laser fit.

| Measurement | Pickup | Delivery |
| --- | ---: | ---: |
| Distinct map-to-base transforms before edge lock | 72 | 82 |
| Oldest transform in simulation time | 41.7 ms | 41.7 ms |
| First edge fit from target | 629.1 mm | 691.0 mm |
| Stopped laser position difference from simulator | 2.73 mm | 2.37 mm |
| Scans during reversal | 54 | 26 |

The arm lifted the block 47.2 mm. AMCL position differed by 3.2 mm at
the handoff scan. Peak carry drift was 4.5 mm. The receipt verified
withdrawal with 0.0 mm of reported shift and 0.00006 rad of rotation.
This run predates the extra RGB-D measurement before driving. The
three frames here were taken at the pickup table.

### Short can in the walled room

[First Navigation attempt](mujoco-nav-can1-2026-12-23.json), MuJoCo,
`4df381b7`, `mobile_fetch_lab_f100_can_walled`. The F100 took three
overhead frames before driving and three fresh frames at the pickup
table. Both estimates put the can at (1.3600, 0.0000, 0.5449) m.
After a 46.5 mm lift and laser reversal the loaded Nav2 goal handed
over. At a simulated 200.404 s, the fitted base was at (0.4882, 0.8664) m
with yaw 1.0458 rad. This puts the laser 0.078 m outside the right end
of the delivery face. The side and front occasionally separated in
range. When they merged the controller lost the fit, stopped and kept
the loaded footprint. No delivery or withdrawal was recorded.

The revised controller requires the perpendicular from the laser to
fall within the measured front edge before acquiring it. This keeps
the turn under map guidance until the scanner faces the table. The
final 12 cm still require a full laser fit.

[Second attempt](mujoco-nav-can2-2026-12-23.json), `ba213113`. The two
camera observations agreed, but the can slipped on lift. The gripper
closed with 1.82 and 3.01 N on its pads. The tool rose 47.8 mm while
the can rose 32.8 mm. The controller refused to drive with a lift
below 40 mm. The next revision requires at least 2 N per pad on
three independent contact samples for the MuJoCo can. The block
profile and the continuous contact threshold during travel stay unchanged.

[Third attempt](mujoco-nav-can3-2026-12-23.json), `dd4779f5`. The pads
reached 2.07 and 2.72 N before lift, yet the can rose only 33.3 mm.
The force check alone did not prevent slipping. We computed the wrist
orientation from the recorded arm joints, source URDF and configured
TCP transform at closure. The first run lifted at +90° with joint 3
near −0.75 rad. The next two used −90° with joint 3 near +0.75 rad.
The MuJoCo F100 profile now prefers +90° relative to the base when
ranking equivalent cylinder grasps. Collision and reach checks still
apply to every candidate.

[Fourth attempt](mujoco-nav-can4-2026-12-23.json), `8cab9553`, passed
in 232.39 s. The F100 used the preferred wrist orientation and three
overhead frames for each measurement, at simulation times 4.004 and
16.804 s. Both cameras published color, depth and calibration with a
common timestamp. Closing forces were 2.78 and 2.15 N. The lift was
46.8 mm. Both costmaps acknowledged the loaded outline before Nav2
transit. At handoff AMCL differed from the simulator by 23.1 mm.

| Measurement | Pickup | Delivery |
| --- | ---: | ---: |
| First frontal edge fit from target | 630.9 mm | 547.5 mm |
| Laser position difference from simulator at rest | 5.68 mm | 2.25 mm |
| Scans during reversal | 59 | 54 |

The can remained upright at (0.4540, 1.9650, 0.5449) m. Peak shift
during withdrawal was 0.0 mm at the recorded precision, with 0.00003 rad
of rotation. During transport, peak object movement relative to the
base was **24 mm** against the 30 mm limit. This includes arm and base
motion as well as any slip. The three earlier attempts used different
controllers. This is a single measured delivery on the fourth revision.

### PyBullet short can

[December 23, GUI Navigation](pybullet-nav-can1-2026-12-23.json) completed
on `mobile_fetch_lab_f100_can_walled` in 507.22 s. The base revision was
`8dcd3c4a` with local changes. The pick node hash matches `a1dee7cb`.
The PyBullet pad sensor had yet to be rebuilt. The run predates laser-based
arm placement and the qualifier's individual accepted-frame timestamp checks.

Both overhead measurements used three frames. The last images were at
2.304 and 13.496 simulation seconds, before driving and after the pickup
stop. The robot lifted the can 42 mm. Its peak movement in the chassis
frame was 6.1 mm. Both costmaps acknowledged the loaded outline, and Nav2
handed the goal over for direct docking. The AMCL position error at the
matched handoff sample was 11.3 mm.

| Measurement | Pickup | Delivery |
| --- | ---: | ---: |
| Map transforms used on approach | 73 | 78 |
| Laser position difference from simulator at rest | 2.04 mm | 2.24 mm |
| Laser scans on approach | 38 | 93 |
| Laser scans during reversal | 54 | 26 |

The can finished upright at (0.45205, 1.96351, 0.54499) m. Peak movement
during withdrawal was 0.01 mm and 0.00016 rad. This is one delivery.

### Planning placement from the delivery scan

[MuJoCo Navigation, December 26](mujoco-nav-can5-2026-12-26.json) on
`mobile_fetch_lab_f100_can_walled`, revision `264ddd2c`, completed in
243.26 s. The GUI qualifier verified the source observations as well as
the user request, loaded Nav2 handoff and release.

- The pickup survey used frames at 4.204, 4.404 and 4.604 s. The second
  observation used 17.204, 17.404 and 17.604 s after laser docking. Times
  are rounded simulation seconds. The laser position differed from the
  simulator by 4.30 mm at pickup and 2.27 mm at delivery.
- The robot lifted the can 46.8 mm. Both costmaps confirmed the loaded
  footprint. AMCL position error at the matched handoff sample was 30.8 mm.
- Across 1,780 bilateral samples the pressure centre shifted at most
  5.00 mm on the left pad and 13.49 mm on the right. The maximum movement
  relative to the chassis was 18.4 mm. These measure different effects.
- The delivery scan at 223.004 s supplied the planner's x, y and yaw
  (0.4522 m, 1.5119 m, 1.5688 rad). The simulator supplied height and the
  independent check. The final can position was (0.45056, 1.966, 0.54491) m.
  During withdrawal the maximum recorded movement was 0.00 mm and 0.00004 rad.

The pickup arm pose, chassis height, payload custody and safety checks
still depend on simulator feedback. This run covers the new placement path
once on MuJoCo. PyBullet's earlier result used the previous planner.

## Harmonic short can

[Gazebo Display on December 26](gazebo-display-can2-2026-12-26.json)
failed in the walled can room on `a83d20f5`. Three overhead frames at
10.8, 11.0 and 11.2 simulated seconds located the can. The measured
lateral tool error fell from 7.25 to 1.24 mm. Closure produced 1.095 and
1.107 N. During lift the right pad unloaded completely and the controller
stopped. The last sample was about 22 mm above the initial height.

The new Gazebo can settings request 1.65 N and require 1.35 N per pad
through settling. Extra shaft deflection up to 0.040 rad is available
only while both pads report the selected object. Losing contact returns
the limit to 0.026 rad. Block settings and the contact-loss stop are
unchanged. A full delivery under these settings remains unverified.

## Two-table pickup geometry

The [scan samples](stopped-scans.json) come from the MuJoCo and PyBullet
can deliveries above. For each archived scan stream, the selected scan is
the one closest to the last accepted pickup image. The sample includes
the corresponding ground-truth base position and yaw at the exact same
timestamp. Only the replay check sees those values. Null denotes a
nonfinite range. Each report links the complete stream and its SHA-256.

During overhead Navigation, reacquire the pickup table at rest during
the camera observation. Its edge gives heading and distance. Use the
perpendicular face of the other table in the same scan for the lateral
position. Require 12 consecutive returns across 25 cm with at most
3 mm of variation and a correction consistent with the first table's
laser interval. Retain the stopped delivery scan for placement.
Reject incomplete or stale fits and a moving base. The previous runs
predate this pickup change.

## Two-table pickup and scan-based placement

[MuJoCo Navigation, December 27](mujoco-nav-can6-2026-12-27.json) ran
`2b7b26a4` on `mobile_fetch_lab_f100_can_walled`. The two overhead views
used three frames each. At the pickup stop the fit used 231 pickup edge
returns and 39 perpendicular delivery edge returns, correcting the lateral
estimate by +3.06 mm. Both arm plans used the corresponding stopped laser
pose for x, y and yaw. The controller took height from the simulator.
The GUI qualifier verified both fits, loaded Nav2 handoff and withdrawal.

The task took 228.63 s. The lift was 46.8 mm. Peak object drift relative
to the base was 17.8 mm. The controller observed 1,697 paired pad contact
positions. Peak local shifts were 5.98 and 14.41 mm. The delivery stop
differed from the laser fit by 2.31 mm. Peak displacement after release
was 0.00000 m and rotation was 0.00004 rad at receipt precision.

The next version uses the median stopped base heights in the successful
December 20–26 Navigation receipts here. The pickup and delivery values
are −3.9 / −3.8 mm in MuJoCo and −1.9 / −1.8 mm in PyBullet. These are
base-frame origins relative to the flat lab floor. The simulation pose
can veto a discrepancy over 1 mm. The scan does not measure height.
This calibration does not apply on uneven ground.

## Harmonic alignment window

[Gazebo Display, December 27](gazebo-display-can3-2026-12-27.json) at
`9cf85990` stopped during descent before testing the stronger closure.
The controller had five tool readings but rejected the alignment window.
The receipt lacks the span and age of that window. The newer controller
records both and observes the tool between joint-settle events. It still
requires settled joints, the full dwell and stable tool alignment.

[Harmonic can4](gazebo-display-can4-2026-12-27.json) used the alignment
change at `0b74e8c5` and the controller sources recorded in the report
(height calibration at `45ca183d`, inactive in Display). The stable
reading put the tip 10.01 mm away, beyond the allowed 8 mm correction.
The final measured tilt was 0.61°. The tip was 8.2 mm further along world
x than its planar estimate. This run also stopped before closure.

The next version rotates the private planning model by the measured
orientation of the mounted arm's base. The obstacle and can stay in their
world poses. The Gazebo can is the only object using this option. Roll and
pitch come from simulated odometry. Neither the 8 mm maximum correction
nor the 1.25 mm closure tolerance changed.

## Calibrated height

[MuJoCo Navigation can7](mujoco-nav-can7-2026-12-27.json) at `45ca183d`
used the table laser with the flat-floor calibration for both arm
plans on `mobile_fetch_lab_f100_can_walled`. Live height differed by
less than 0.003 mm from both calibrated values. The controller used
the two-table fit to correct pickup laterally by −3.39 mm. The independent
simulator checks, bilateral pad observations and release checks remained
active. This is a simulation result.

The task completed in 227.95 s. Lift was 46.4 mm and peak drift was
16.2 mm during the loaded handoff and approach. The carry recorded
1,672 paired contact locations. Delivery laser error was 2.47 mm.
Withdrawal shifted the can 0.00000 m and 0.00003 rad at report precision.
Arm planning, localization and withdrawal checks all passed. After
the task and launch SIGINT, RViz exited with signal 11, joy_teleop
reported a second shutdown and the arm executor failed while taking
a subscription message. The launch parent returned zero. These errors
are outside the delivery measurement.

## Short can across simulators on December 27

All five records use `asset_elephant_myagv_pro_pro630_f100` on
`mobile_fetch_lab_f100_can_walled`, with overhead RGB-D targeting
`fetch_can` and `drop_table`. Display uses direct base control.
Navigation includes a loaded Nav2 leg. The records include the exact
launch command, source hashes and observed stages.

| Backend and mode | Revision | Time | Outcome |
|---|---|---:|---|
| [Isaac Display](isaac-display-can1-2026-12-27.json) | d0f1c8f4 | 225.83 s | Delivered, 47.7 mm lift, 4.4 mm peak drift, withdrawal verified |
| [PyBullet Display](pybullet-display-can1-2026-12-27.json) | d0f1c8f4 | 258.43 s | Delivered, 45.5 mm lift, 3.3 mm peak drift, withdrawal verified |
| [MuJoCo Display](mujoco-display-can1-2026-12-27.json) | d0f1c8f4 | 14.02 s | Stale articulation state after planning |
| [Gazebo Display](gazebo-display-can5-2026-12-27.json) | d0f1c8f4 | 202.57 s | Corrected to 1.16 mm alignment, lost bilateral contact during lift |
| [PyBullet Navigation](pybullet-nav-can2-2026-12-27.json) | 56c97626 | 497.85 s | Lifted 47.6 mm, lost pad contact during recovery after stalled progress |

The PyBullet Navigation result leaves the [earlier success](pybullet-nav-can1-2026-12-23.json)
specific to that run. The new PyBullet loaded-goal tree waits two seconds
and retries once without recovery spins or backup. The slower DWB
profile can plan a collision-checked reversal. The Gazebo can lift now
uses a 0.10 rad/s cap. Mobile workcell planning waits for fresh feedback
before issuing arm commands. These changes await repeat runs. The same
pad, alignment and withdrawal checks still apply.

## Short can on December 28

All four headless GUI sessions selected `asset_elephant_myagv_pro_pro630_f100`,
`mobile_fetch_lab_f100_can_walled`, overhead RGB-D, `fetch_can` and
`drop_table`. The base revision was `b6d5c871`. The working tree included
the load estimation and preview changes committed as `cd7b878a`.

| Run | Outcome | Duration | Lift | Peak drift relative to base | Transport pressure samples |
|---|---|---:|---:|---:|---:|
| [PyBullet Navigation](pybullet-nav-can3-2026-12-28.json) | Delivered and withdrew | 558.27 s | 46.5 mm | 2.5 mm | 1,696 |
| [MuJoCo Display](mujoco-display-can2-2026-12-28.json) | Delivered and withdrew | 197.45 s | 46.8 mm | 12.4 mm | 1,182 |
| [Isaac Display](isaac-display-can2-2026-12-28.json) | Delivered and withdrew | 233.87 s | 47.7 mm | 3.8 mm | 245 |
| [Gazebo Display](gazebo-display-can6-2026-12-28.json) | Lost right pad contact on lift | 216.39 s | 21 mm at stop | No carry | No carry |

The PyBullet retry completed laser-based pickup and placement with calibrated
height. Both Nav2 costmaps confirmed the requested polygon around a 98.15 mm
radius load. Encoders gave a 48.95 mm rise. The estimated centre differed
from simulated truth by 6.88 mm. Truth can veto an inconsistent estimate.
Loaded navigation handed off to docking. This run does not establish that
the wait and replan branch ran. Preserve the earlier aborted recovery.

Isaac measured peak pressure centre shifts of 5.005 and 4.095 mm in the
left and right pad frames. Gazebo closed at 1.704 and 1.715 N, then lost
the right pad despite the 0.10 rad/s lift cap. The next trial will hold
the last waypoint on the first dropout and try a 2 N bilateral close.
The original contact timeout still applies.

## Short can with encoder monitoring on December 28 and 29

All four runs selected `asset_elephant_myagv_pro_pro630_f100` on
`mobile_fetch_lab_f100_can_walled` through the GUI with RGB-D, using
`fetch_can` and `drop_table`. The records include the working tree
source hashes based on `310fcc02` and the raw SSD report hashes.

| Backend and mode | Observed outcome |
|---|---|
| [MuJoCo Navigation](mujoco-nav-can8-2026-12-28.json) | Delivered and withdrew in 218.32 s. Both costmaps acknowledged the camera and encoder polygon. The encoder estimate moved at most 3.19 mm across 1,565 samples. The separate timing helper failed, so timings here use the task receipt. |
| [PyBullet Navigation](pybullet-nav-can4-2026-12-28.json) | Stopped after handoff at 31.9 mm of predicted movement against a 30 mm limit. The earlier completed run predates this check. Direct loaded turns for this can now have a 0.095 rad/s cap. |
| [Gazebo Display](gazebo-display-can7-2026-12-28.json) | Lost pose feedback during observation. The camera can now wait up to three seconds for a fresh observation with the base stopped. |
| [Gazebo Display repeat](gazebo-display-can8-2026-12-29.json) | Timed out closing the jaws. Joint 4 was 0.0101 rad from target. Both final pad readings were zero. The next wrist tuning increases stiffness and damping within the existing torque cap. |

For a loaded run, check `encoder_carry_verified` in addition to
`camera_footprint_verified`, laser alignment, placement and withdrawal.
Encoder motion measures the gripper transform. It cannot detect all
object slip. The simulator object check remains independent.

### December 29 lift repeats

The [PyBullet repeat](pybullet-nav-can5-2026-12-29.json) stopped at
39.4 mm of lift against the 40 mm minimum. It never tested the new
loaded turn limit. [Gazebo](gazebo-display-can9-2026-12-29.json)
completed closure with 2.64 N on both pads after wrist tuning, then
lost bilateral contact during lift. Neither completed delivery.

## December 29 short can repeats

[Gazebo Display](gazebo-display-can10-2026-12-29.json) lifted the can 45.8 mm with both pads loaded, then lost left contact during carry. The [PyBullet Navigation GUI](pybullet-nav-can6-2026-12-29.json)
timed out waiting for the pick button to enable. This leaves the slower
PyBullet lift unmeasured.

## PyBullet localization startup on December 30

[Two consecutive GUI attempts](pybullet-localization-2026-12-30.json)
loaded the map image and then logged a timeout sending the
`/map_server/change_state` reply. AMCL did not reach configuration.
Both jobs stopped before the pick request. Neither tests lift speed.

The F100 launch now creates the localization manager with autostart
disabled. A helper checks the map server and AMCL state services using
wall time. It can repeat an unanswered state query, but sends STARTUP
only once to avoid issuing duplicate transitions. The GUI still
requires Nav2 readiness. Check the manager confirmation before
interpreting the next lift trial.

The [first startup probe](pb-can8-startup.json) recovered after a missing
map-server state reply and confirmed localization startup. The behavior
tree navigator then lost its transition response. The navigation manager
now uses the same service checks for the F100.

## December 30 PyBullet Navigation

[Can run 9](pybullet-nav-can9-2026-12-30.json) completed the walled short-can
mission in 615.3 s with RGB-D, encoder monitoring during carry, laser docking,
both costmap confirmations, placement and verified withdrawal.
[Startup timing](pb-can9-startup.json) covers both lifecycle managers.
The overlay now points to this successful run. Earlier failures remain in this folder.

## December 31 Gazebo carry timing

[Run 10](gazebo-display-can10-2026-12-29.json) used a two-second wall-clock
ramp. Gazebo advanced much more slowly. Apply the ramp in simulation time
in Display as well as Navigation and retain steady command renewal, contact
checks and immediate Stop. A full delivery still needs a measured repeat.

[Run 11](gazebo-display-can11-2026-12-31.json) stopped before closing.
The first correction reduced the measured horizontal error from 1.73 to
1.52 mm but crossed the target. For a compliant Gazebo mount, allow a
single half-step after the first correction if the error reverses direction
and decreases by at least 10%. The planner still checks the path and the
jaws stay open until a fresh measurement meets the 1.25 mm tolerance.

[Run 12](gazebo-display-can12-2026-12-31.json) went directly from descent
to closure without needing the new alignment retry. Both pads loaded above
2 N. As the joint angle dropped from 0.476 to 0.465 rad against the
unchanged 0.427 rad reference, the measured loads fell below 1.4 N.
Both pads lost contact during lift. The stored lift samples retain the
individual forces, shaft readings and references.

The next trial meters small additional closing commands during lift only
when both pads still have fresh contact and both loads are below the target.
Take-up is bounded by the planned closure, the 0.05 rad shaft deflection
limit and a total of 0.012 rad at no more than 0.01 rad/s of contact time.

[Run 13 at 1000 Hz](gazebo-display-can13-2026-12-31.json) stopped during
lift. The command moved from 0.426 to 0.425 rad while both pads still
reported contact. The left load then fell to zero. The logged command
stayed at 0.425 rad during the dropout. Keep the failed result and the
bilateral requirement. The queued 2000 Hz comparison uses the same
geometry, contact thresholds and controller settings. Verify the session's
actual rate before comparing attempts. The default remains 1000 Hz.

### December 31 higher-rate can trial

[Gazebo Display run 14](gazebo-display-can14-2026-12-31.json) confirmed
2000 Hz in the staged session. The five horizontal offsets were within
0.632 mm of the latest one. The oldest observation was 4.644 seconds old
at timeout, beyond the 4 second window. Closure was correctly withheld.
This leaves lift retention at 2000 Hz unmeasured. Inspect the cadence of
paired tool and object feedback before changing the controller.

### December 31 can closure at 2000 Hz

[Run 15](gazebo-display-can15-2026-12-31.json) reduced the measured
horizontal alignment error from 3.57 to 1.21 mm, within the 1.25 mm
limit. The arm entered the close stage at 341.52 wall seconds and timed
out at 461.70. The final controller message reported left and right loads
of 0.144 and 0.107 N, well below the 1.65 N pre-lift requirement. No lift
was attempted. All 103 manipulation tests had passed before this run.

Run 16 returns to the 1000 Hz baseline. Once both pads touch, the command
now advances 1–4 mrad per new, fresh contact frame according to the weaker
pad's shortfall from the target load. The independent preload, drift,
deflection and contact-loss checks remain active.

### January 2 alignment timeout

[Run 16](gazebo-display-can16-2027-01-02.json) at 1000 Hz stopped before
closure. At the final check the base was turning at 0.010006 rad/s, just
over the 0.01 limit. The five-sample window cleared while still in the first
simulated second. This changed the deadline from simulated to wall time.
The follow-up retains the simulated deadline while observations are fresh
and the base is moving. It still clears the window, requires five stable
pairs and stops after 40 wall seconds even if the simulator stalls.
The 105 tests before run 16 did not measure the new grip under load.
