# Native dexterous hands and coupled grippers

October 14, 2026, R5.8.native_hands (Allegro and Shadow Hand added November 20). Six installed source models have
experimental controls in the normal Robot Lab GUI. This implements coordinated
motion and contact feedback; it does not certify an object grasp, lift or
all-map/all-backend mission. Panda keeps its separate measured gripper workflow.

| Robot variant | Motors and coordinates | Hand controls |
|---|---|---|
| `menagerie_shadow_dexee` | Original 12 `mujoco.pid` position actuators, radians, asymmetric source torque limits | Three finger groups; Curl, Pinch F0 + F1, Spread, Open (with the object fixture also Synthesized tripod, listed first); individual joint targets and taught replay |
| `menagerie_robotiq_2f85` | Original coupled tendon, source control 0–255, original ±5 actuator effort bounds | Normalized closure, Open, measured coupled-finger contact/effort interruption |
| `menagerie_robotiq_2f85_v4` | Its own source linkage/tendon/equality model | Same controls with its own source/plant identity |
| `menagerie_umi_gripper` | Original coupled position tendon, 0–0.05 m; six source placement actuators remain separate | Normalized closure and Open; existing placement jogging and taught replay |
| `menagerie_wonik_allegro` | Original 16 joint position servos (kp 1 N·m/rad), radians, no source effort clamp (the lab effort threshold applies); right hand, palm up, mounted at 0.15 m | Thumb, Index, Middle and Ring groups; Curl and Open (with the object fixture also Synthesized tripod, listed first); individual joint targets and taught replay |
| `menagerie_shadow_hand` | Original 20 position servos: wrist and thumb joints, and per finger J4, J3 and one J0 tendon driving J1 + J2 (radians, J0 = J1 + J2); source effort clamps (±1 N·m fingers); right hand, palm up, mounted at 0.15 m | Wrist, Thumb, First, Middle, Ring and Little groups; Curl and Open (with the object fixture also Synthesized tripod, listed first); individual targets and taught replay |

All assets are already installed on the SSD. No GUI download is needed. The
source remains pinned to Menagerie `4d038b3feae26ec82b46a4d586379114012a8ac7`.
DEX-EE's source PID implements position-error P/I/D with integral and slew
bounds; Robot Lab uses that implementation instead of substituting a torque
controller. [Upstream PID description](https://github.com/google-deepmind/mujoco/blob/3.3.6/plugin/actuator/README.md),
[pinned DEX-EE model](https://github.com/google-deepmind/mujoco_menagerie/blob/4d038b3feae26ec82b46a4d586379114012a8ac7/shadow_dexee/shadow_dexee.xml).

## Use the GUI

1. In Launch choose the hand variant, **MuJoCo**, **Display**, and a world
   suited to the fixed mount. Start with `nav_empty`.
2. Open **Hand** in the control column. Click **Enable hand controls for next
   Run**, or check **Native joint controls (experimental)** in Launch. The
   generated command gains `enable_native_articulation:=true`. This selection
   starts no motion. Existing saved profiles preserve this opt-in.
3. Click **Run**. Pose controls remain disabled until the selected launch
   supplies fresh measured hand state and its source/motor identity.
4. Choose a finger group and pose. A closure fraction of 0 is open and 1 is
   the reviewed pose template; it is not a requested contact force. Spread
   applies to DEX-EE's lateral J0 coordinates. Begin with a small fraction.
5. Click **Apply hand pose**. Editing selectors or limits alone sends no
   command. **Open selected fingers** releases that selected group;
   **Stop hand / hold** holds every measured articulation coordinate.

DEX-EE curl uses explicit source-bounded targets J1 = −0.4, J2 = 0.9,
J3 = 0.5 rad at closure 1. J0 spread is at most ±0.25 rad. The pinch template
curls F0/F1 and opens F2. These are operator pose templates, not learned or
object-specific grasp policies. Only Apply activates them. Command targets
are slewed at most 0.4 rad/s and retain the original plugin's slew bound. Other channels use their
existing native rate limits.

The standard native joint selector, Use measured, Home, Stop and taught
sequence controls remain available. Teach captures actual settled source
coordinates. Saved sequences are source-matched and replay actual motors;
coordinate completion says nothing about whether an object stayed grasped.

## Run

The equivalent launch, after sourcing ROS and `install/setup.bash`:

```bash
source scripts/ssd_env.sh
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=menagerie_shadow_dexee simulator:=mujoco \
  mode:=display map_name:=nav_empty enable_native_articulation:=true
```

## Understand the guard and measurements

For the experimental free-object workflow, select **Add free grasp object on
next Run** in Hand. It enables native controls and adds `grasp_fixture:=true`
to the command. The object is authored on a pedestal from actual collision-pad
vertices; visual-only pad origins are excluded. **Grasp object** closes the
source motors and reports opposing contact, actual support and slip.
**Release object** opens the hand; the cube remains a free physics body and
can rest on its support. Fixture selection is locked during a run.

Grasp guards freeze the current bounded closing setpoint to retain contact
preload. Regular pose guards and Stop/heartbeat loss use measured-coordinate
hold instead. Grasp status downgrades on contact loss; support is computed
from actual world contact forces, not inferred from a previous hold state.
There is no automatic resume. A displayed contact hold is not proof of a
stable lift or pick/place mission. The normal Robotiq diagnostic records a
12 N contact overshoot despite a 2 N threshold; this is not force regulation.

**Guard closure** stops advancement of each affected finger group when its
summed external normal contact force exceeds the selected threshold, or a
source actuator reaches the selected fraction of its signed effort bound.
Robotiq fingers are mechanically coupled, so they stop as one group. DEX-EE
finger groups stop independently. Other groups can continue their explicit
targets. A fresh Open, Apply or Stop is required; there is no automatic resume.

Contact readings are actual `mj_contactForce` normal forces in N. Hand
self-contact is excluded from the external-object sum. Actuator effort is
reported separately: N·m for DEX-EE and Robotiq, N for the UMI sliding tendon
and placement translations. Original force bounds, gains, PID settings,
transmissions, equality constraints and collision geometry are preserved.
UMI authors no tendon force clamp: its explicit advancement threshold is
2 N × effort fraction above the source spring/damping load projected through
its tendon. Neither that threshold nor any contact guard imposes
a hard contact-force limit; readings may overshoot between simulation steps.

Stop, rejection, reset and 0.8 wall-second operator-heartbeat loss hold
measured coordinates and clear owned PID integral/previous-setpoint memory.
No live joint pose/velocity, object pose or attachment is written. Holding a
position still uses the source actuator and can exert force. Use Open to
release contact; it differs from Stop.

Actual feedback is `/articulation/state` plus `/joint_states` and native body
TF for RViz. The state includes a unique plant id, source SHA, executed
motor/coupling contract SHA, measured coordinate/rate/effort, original effort
bounds, pose state, external contacts and blocked groups. Foreign/stale GUI
requests cannot initiate a hand pose. No motion occurs merely by selecting a
robot, arming input, choosing a template or opening this panel.

Measurements are unclipped. Source soft joint limits can permit small real
excursions beyond the command bounds; the readout shows those excursions.
Hold uses the nearest allowed command in that case. Jog inside the command
bounds before teaching that configuration. Derived feedback/body transforms
are refreshed at publication without advancing physics, so they agree with
the joint state's simulation timestamp.

## Implementation and validation handoff

### Lift on the support stage (Robotiq, DEX-EE)

Fixed-mount hands have no vertical axis of their own. With **Add free grasp
object on next Run**, their fixture's pedestal is a lab support stage: a
gravity-compensated slide with a bounded position motor. It touches only
the object.

- **Lift and hold object** drops the stage at up to 2 cm/s by the lift
  height. The object is lifted relative to its support and hangs in the
  fingers; the hand itself does not move.
- **Lower to start** raises the stage until it measures support again,
  pressing at most 2 N.
- The same measured checks as UMI apply, with heights taken relative to the
  support.

Both Robotiq variants and DEX-EE pass grasp → lift 5 cm → hold → return →
supported release in the normal GUI.

### DEX-EE synthesized tripod

With the object fixture, DEX-EE does not use its Curl template. On Run it
plans a grasp for the box:

- the thumb presses the middle of one face;
- the two other fingers press the opposite face, all at the box's
  mid-height;
- each finger's joint targets come from the hand's own kinematics, and the
  box is placed where the three contacts give the best force closure.

The hand starts open at the plan's approach pose. **Synthesized tripod** is
the first pose, so **Grasp object** uses it, and **Open** returns to the
approach pose rather than to straight fingers.

```bash
xvfb-run -a -s "-screen 0 1600x1000x24" python3 scripts/qualify_native_hand_gui.py \
  --robot menagerie_shadow_dexee --output /workspace/molar/robot_lab_runtime/hands/dexee
```

[DEX-EE measured runs](../status/evidence/r58-dexee-synthesis-2026-11-19/README.md).

**Run it from the command line:**

```bash
xvfb-run -a -s "-screen 0 1600x1000x24" python3 scripts/qualify_native_hand_gui.py \
  --robot menagerie_robotiq_2f85 --output /workspace/molar/robot_lab_runtime/hands/robotiq
```

[Measured runs and the DEX-EE diagnosis](../status/evidence/r58-hands-2026-11-17/README.md).

### Source-axis object transport

UMI exposes **Object lift height**, **Lift and hold object** and **Lower to
start** in the existing Hand page. Add the free-object fixture before Run,
establish measured opposing contacts with Grasp object, wait for the source
axis to settle, then explicitly request a 2–15 cm lift. This commands the
original vertical position motor at its original bounded rate and keeps the
finger preload. Other fixed-mount hands require an arm transport adapter: the URDF bench hands have one on the
Franka FER ([below](#a-bench-hand-on-an-arm-pybullet-and-isaac-urdf)).

Completion requires measured object height, low speed, no environmental
support, retained opposing contacts and bounded finger-relative translation
and rotation for one simulated second. Moving the whole hand is no longer
mistaken for object slip. **Lower to start** returns the original source-axis
setpoint; a supported return requires actual settled support. Press **Release
object** afterward: `released` only means finger contact has ended;
`supported_release` requires one simulated second of supported, settled motion.

Stop, manual commands, invalid requests, contact loss, changed axis, new or
worsening external finger contact, stale simulation clock and lost operator
heartbeat interrupt transport. There is no automatic resumption. A current
source/backend GUI mission receipt is required before qualifying this workflow;
protocol checks and the availability of these buttons are separate evidence.

The UMI adapter uses zero for the authored clear opening and positive tendon
coordinates for closure. The fixture cube is centred between the distal
orange finger meshes, excluding holder/rail geometry. Its six source placement
motors receive bounded gravity feedforward through their original position
controls (maximum offset 0.4 m for translation and 0.2 rad for rotation).
The free cube's weight contributes only while measured opposing contacts hold
it without environmental support. No gains, source limits, object pose or
external generalized-force arrays are changed.

On return, source friction may leave a small gap above the original support.
The controller can descend at 2 mm/s for at most 3 mm to seek actual support;
normal contact/force/deadline guards remain. One pinned UMI component run lifted
49.0 mm, used 1.52 mm seating travel, then confirmed supported release. This
is separate from normal GUI and additional object/backend qualification.
[Measured component receipt](../status/evidence/manipulation-2026-11-14/README.md).

Read [the exact diagnostic scope and retained failures](../status/native-hands-2026-10-14.md)
and [the receipt](../status/native-hands-receipt-2026-10-14.json). Start from
the existing normal GUI producer on the SSD, not a replacement simulator or
direct pose writes. The initial hand implementation remains experimental.

For a new hand adapter, review the exact installed XML, actuator/plugin
semantics, source license, joint/tendon/equality bounds and transmission.
Bind the executed compiled motor/coupling arrays to the source before enabling
controls. Do not interpret a motor as a position servo because it has a
control range. Plugin proxies in the current Python binding caused a retained
segfault in a diagnostic; use compiled attributes and explicit source config.
Only connect/weld anchor coordinates tolerate 1e-12 numerical rounding after
global spawn; joint/tendon coefficients and motor parameters stay exact.

Later validation should cover all fingers/templates, full range and spread,
contact/effort interruption, heartbeat loss, Stop/reset during closure and
replay, GUI/process loss, and bounded source effort. For a grasp claim add a
real collision object, measure both fingers' contact, object pose/velocity,
slip, gravity release and repeated hold/lift behavior. A stationary mounted
hand needs an actual arm or the UMI placement axes for a lift. Do not use a
visual/physics weld as grasp evidence. Arbitrary-object scene editing, learned
grasp selection, raw torque/tendon-motor hands and additional backends remain
separate implementation tasks.

## Regulate an established grasp

November 13 adds **Requested hold force (N / side)** and **Regulate existing
object grasp**. First enable the documented object fixture, Run and establish
an actual two-sided grasp with **Grasp object**. Choose the same closing pose,
set a finite 0.2–5 N request, then explicitly click the regulation button.
Editing the field alone sends no motion.

The controller adjusts bounded source position targets from measured opposing
normal contacts; source PID gains, transmissions and hard actuator limits stay
unchanged. It regulates the weaker side, with a 10% / at least 0.05 N deadband,
normalized closure rate at most 0.03/s and gain 0.02/(N·s). These are declared
lab settings, not calibrated vendor force specifications. The requested effort
fraction still applies; UMI uses 2 N × fraction above the source passive load
where no source force clamp exists.

An existing grasp above twice the requested force enters bounded unloading.
Entry is refused above the declared 50 N observation bound. Further increases
above 110% of its measured entry peak stop it; after unloading, the normal
2× requested-force overload threshold applies. Established non-object fixture
contacts may remain, but rising force or worsening penetration there stops
regulation. New external finger contact, source-effort violation, loss of an
opposing contact, stale/non-finite timing/data, Stop, manual input or heartbeat
loss interrupt regulation. Its lease is bounded to 30 simulated / 60 wall
seconds; continuation requires an explicit new request.

Requested contact force is **not a hard physical force cap**. Stop holds
measured coordinates and may release a loaded object. No automatic regrasp or
object attachment is performed. The native Robotiq component fixture reduced
about 12 N per side to about 5.25 N for a 5 N request, with unchanged source
gains/force limits. This does not qualify the normal GUI mission, other hands,
lift/transport or hardware. [Receipt and retained failures](../status/hand-force-2026-11-13.md).

## The Allegro on PyBullet and Isaac (bench, URDF)

The native hands above are MuJoCo models. The Wonik Allegro also exists as a URDF hand on a lab bench lift for
PyBullet and Isaac (`asset_allegro_bench`, December 10, 2026):

```bash
python3 scripts/provision_allegro_bench.py --download      # pinned dex-urdf; MIT, hand files BSD-3 (SimLab)
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_allegro_bench \
    simulator:=pybullet mode:=display map_name:=allegro_bench     # or simulator:=isaac
python3 docs/status/evidence/r58-allegro-urdf-2026-12-10/allegro_cycle.py
```

- **How it is driven.** Through the shared articulation interface
  (`/molar/articulation/*`, as TIAGo's arm): the lift `hand_lift` and the
  sixteen finger joints, renamed `joint_0_0` … `joint_15_0`.
- **Servos.** The finger servos use the published 0.7 N·m joint torque.
- **The cycle script.** It closes the fingers, then the thumb
  (`allegro_bench.GRASP_STAGES`), lifts the block 5 cm, holds it, sets it
  down and releases it, judged by simulator truth.
- **Results.** PyBullet 3/3 and Isaac 3/3.
- **One grasp per backend (December 20).** `allegro_bench.grasp_stages(simulator)`: PyBullet closes a flatter grasp
  (finger middle and distal 0.4, thumb 0.8/0.4/1.2/1.2), holding at 0.08 rad against the 0.15 limit; it fails on
  Isaac, which keeps the December 10 grasp. `allegro_cycle.py` closes the December 10 grasp on both; for each
  backend's own grasp run
  `docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py --module allegro_bench --simulator <sim>`.
- **Limit.** The grasp tolerates only a few millimetres of placement error.
- **Details:** [receipt](../status/evidence/r58-allegro-urdf-2026-12-10/README.md),
  [December 20](../status/evidence/r58-isaac-self-collision-2026-12-20/README.md#allegro-a-pybullet-grasp-with-margin).

## The LEAP hand on PyBullet and Isaac (bench, URDF)

The open-source LEAP right hand (dex-urdf, MIT) uses the same bench (`asset_leap_bench`, December 17, 2026):

```bash
python3 scripts/provision_hand_bench.py leap --download    # pinned dex-urdf; MIT
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_leap_bench \
    simulator:=pybullet mode:=display map_name:=leap_bench        # or simulator:=isaac
python3 docs/status/evidence/r58-leap-urdf-2026-12-17/hand_cycle.py leap_bench
```

- **Shared bench.** The two hands share one bench (`robot_lab_utils/hand_bench.py`) and one provisioner:
  `provision_hand_bench.py allegro` installs the Allegro as before.
- **Joints.** The sixteen source joints `0`…`15` are renamed `joint_0` … `joint_15`. Their servos keep the source
  0.95 N·m.
- **The cycle script.** It works for either hand: `hand_cycle.py leap_bench` or `hand_cycle.py allegro_bench`.
- **The LEAP grasp (December 23, one for both backends).** A 40 mm block: the thumb swings in unflexed, the fingers
  fold to 1.7, then the thumb flexes and squeezes. The release opens the fingers while holding the thumb, then the
  thumb.
- **Source mass.** The profile declares its massless frames and its 6.046 kg. Until December 23 PyBullet simulated
  5 kg more, and the earlier PyBullet grasp only worked on that heavier hand.
- **Results.** December 23: PyBullet 3/3 (hold tilt 0.02 rad, release 0.4-0.6 mm), Isaac 3/3 (0.03 rad, 0.7-0.8 mm).
- **Details:** [December 23 receipt](../status/evidence/r58-hand-source-mass-2026-12-23/README.md),
  [December 20 receipt](../status/evidence/r58-isaac-self-collision-2026-12-20/README.md),
  [December 17 receipt](../status/evidence/r58-leap-urdf-2026-12-17/README.md).

## The Shadow Hand on PyBullet and Isaac (bench, URDF)

The open-source Shadow Hand E3M5 right (dex-urdf, Apache-2.0) uses the same bench (`asset_shadow_bench`, December 21,
2026). It passes on PyBullet and Isaac, each with its own declared grasp.

```bash
python3 scripts/provision_hand_bench.py shadow --download    # pinned dex-urdf; Apache-2.0 (the hand directory's LICENSE)
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_shadow_bench \
    simulator:=pybullet mode:=display map_name:=shadow_bench
python3 docs/status/evidence/r58-leap-urdf-2026-12-17/hand_cycle.py shadow_bench
# On Isaac (simulator:=isaac), its own grasp (shadow_bench.grasp_stages('isaac')):
python3 docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py --module shadow_bench --simulator isaac
```

- **Joints.** The 24 source joints keep their names: the wrist (WRJ2, WRJ1), FF/MF/RF J4–J1, LFJ5–J1 and THJ5–THJ1.
  J1 and J2 of each finger are independent channels, as in the URDF. The lab's native MuJoCo Shadow couples them
  through its J0 tendon. The finger servos keep the source 2 N·m, the wrist 10 N·m.
- **The grasp.** A 30 mm, 100 g block: every digit takes a pre-shape 10 mm outside the faces, then the first and
  middle fingertips and the thumb squeeze together. The release opens every grasp joint at once.
- **PyBullet settings.** The profile asks for 400 solver iterations. At the default 50 the light finger chain cannot
  hold its pose.
- **Isaac settings.** The contract declares joint armature (`isaac_joint_armature`, the MuJoCo Menagerie Shadow's
  0.0002 kg m² on every hand joint). Without it PhysX held the 17 g middle links 0.25 rad below Home. On Isaac the
  squeeze flexes the thumb tip (THJ1) to 0.05; the bench grasp's extended thumb tip does not reach the block there.
- **Results.** PyBullet 3/3 (hold tilt 0.055-0.073 rad, release 3.5-4.0 mm against 5 mm). Isaac 3/3 (0.039-0.042 rad,
  2.8-3.0 mm).
- **Details:** [PyBullet round](../status/evidence/r58-shadow-urdf-2026-12-21/README.md),
  [Isaac round](../status/evidence/r58-shadow-isaac-hold-2026-12-21/README.md).

## The Robotiq 2F-85 on PyBullet and Isaac (bench, URDF)

Robotiq's own `robotiq_description` (BSD-3-Clause) on the same bench (`asset_robotiq_bench`, December 23, 2026):

```bash
python3 scripts/provision_hand_bench.py robotiq --download    # pinned robotiq-ros; BSD-3-Clause
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_robotiq_bench \
    simulator:=pybullet mode:=display map_name:=robotiq_bench        # or simulator:=isaac
python3 docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py --module robotiq_bench --simulator pybullet
```

- **Joints.** You command one joint, `robotiq_85_left_knuckle_joint` (0 open, 0.8 closed). The other five follow it.
- **The grasp.** A 40 mm, 100 g block: the knuckle goes to 0.40, then to 0.55, which is past the block, so the servo
  squeezes. Opening the knuckle releases it.
- **Servo.** 2 N·m, about 35 N at a pad. The source's 50 N·m limit would be about 880 N.
- **Isaac settings.** The contract declares joint armature on the linkage. Without it the linkage gave way on Isaac
  and one of three releases failed.
- **Results.** PyBullet 3/3 (hold tilt 0.03 rad, release 0.5 mm), Isaac 3/3 (0.008 rad, 0.7-0.8 mm).
- **Details:** [receipt](../status/evidence/r58-robotiq-urdf-2026-12-23/README.md).

## The UMI gripper on PyBullet and Isaac (bench, URDF)

MuJoCo Menagerie's `umi_gripper` (MIT), converted to URDF, on the same bench (`asset_umi_bench`, December 23, 2026):

```bash
python3 scripts/provision_hand_bench.py umi --download    # pinned mujoco_menagerie; MIT
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_umi_bench \
    simulator:=pybullet mode:=display map_name:=umi_bench        # or simulator:=isaac
python3 docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py --module umi_bench --simulator pybullet
```

- **Joints.** Two slides, `left_finger_joint` and `right_finger_joint` (metres; 0 is open). Command both alike: the
  source pulls them with one tendon.
- **The grasp.** A 40 mm, 100 g block: both slides go to 19 mm, then to 30 mm, which is past the block, so the servos
  squeeze with 6 to 8 N.
- **What the URDF leaves out.** The spring that opens each finger, and the six joints that position the native model.
- **Results.** PyBullet 3/3 and Isaac 3/3; the block moves less than 0.1 mm at grasp and release.
- **Details:** [receipt](../status/evidence/r58-umi-urdf-2026-12-23/README.md).

## The DEX-EE on PyBullet and Isaac (bench, URDF)

MuJoCo Menagerie's `shadow_dexee` (Apache-2.0), converted to URDF, on the same bench (`asset_dexee_bench`, December 23,
2026):

```bash
python3 scripts/provision_hand_bench.py dexee --download    # pinned mujoco_menagerie; Apache-2.0
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_dexee_bench \
    simulator:=pybullet mode:=display map_name:=dexee_bench        # or simulator:=isaac
python3 docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py --module dexee_bench --simulator pybullet
```

- **Joints.** Three fingers, `F0` (the thumb), `F1` and `F2`, with four joints each: `F0_J0` to `F2_J3`, in radians.
- **The grasp.** A tripod on a 40 mm, 100 g block: the thumb against the two fingers. The hand starts open, because at
  zero a fingertip would be inside the block.
- **What the URDF leaves out.** The source's PID servos and its gravity compensation; the lab servos carry the fingers.
- **Results.** PyBullet 3/3 and Isaac 3/3.
- **Details:** [receipt](../status/evidence/r58-dexee-urdf-2026-12-23/README.md).

## A bench hand on an arm (PyBullet and Isaac, URDF)

A bench hand rides on an arm, which carries the bench block 0.3 m from one support to another (December 23, 2026):

| Hand | Arm | Robot | Map | PyBullet | Isaac |
|---|---|---|---|---|---|
| LEAP | Franka FER | `asset_leap_fer` | `leap_fer_transport` | 3/3 | 6/6 |
| Shadow | Universal Robots UR10e | `asset_shadow_ur10e` | `shadow_ur10e_transport` | 3/3 | 7/7 |
| Allegro | Franka FER | `asset_allegro_fer` | `allegro_fer_transport` | 3/3 | 3/3 |
| Robotiq 2F-85 | Franka FER | `asset_robotiq_fer` | `robotiq_fer_transport` | 3/3 | 3/3 |
| UMI gripper | Franka FER | `asset_umi_fer` | `umi_fer_transport` | 3/3 | 3/3 |
| DEX-EE | Universal Robots UR10e | `asset_dexee_ur10e` | `dexee_ur10e_transport` | 3/3 | 3/3 |

```bash
python3 scripts/provision_hand_arm.py leap --download   # or allegro, shadow, robotiq, umi, dexee; the hand's source and the arm maker's description
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_leap_fer \
    simulator:=pybullet mode:=display map_name:=leap_fer_transport        # or simulator:=isaac
python3 scripts/hand_transport_cycle.py leap_bench --simulator pybullet \
    --description /workspace/molar/robot_lab_runtime/external_assets/models/asset_leap_fer/<identity>/robot.urdf
```

For the Allegro the module is `allegro_transport`, for the Shadow `shadow_bench`, for the Robotiq
`robotiq_bench`, for the UMI `umi_bench`, for the DEX-EE `dexee_bench`.

- **From the GUI.** Choose the robot, its map and PyBullet or Isaac, then Run. The **Mobile arm** page then shows
  **Block transport**. **Run transport** starts the same cycle and shows its current stage, then the verdict and the
  placing error; the report and log go to `hand_transport/` in the runtime folder. While it runs the page's other motion
  controls are off. Stop, leaving the page, a changed selection or lost feedback ends the cycle first and then holds the
  measured joints. Each launch allows one run, because the block has moved afterwards: restart the simulation for another. A stopped
  hand may drop the block. `scripts/qualify_hand_transport_gui.py` repeats this on a virtual display.
- **The arm.** The FER is written from franka_description's own YAML (kinematics, limits, inertials) and meshes,
  without its gripper; servos follow the lab rule from the source limits and home is Franka's `ready` pose. The UR10e
  is written the same way from Universal Robots' `ur_description` (BSD-3-Clause). It carries the Shadow, which is
  heavier than the FER's 3 kg payload, and spawns at home.
- **The mount.** A 10 mm adapter plate on the flange holds the hand palm down in its bench orientation, so the bench
  grasp keeps its pose to the block. The Allegro is the exception: it uses its own transport grasp
  (`allegro_transport`), which puts nothing under the block. A bench module declares `ARM_MOUNT_XYZ` (its root
  under the plate) and `BENCH_BLOCK` to be mountable, and may name its `ARM`.
- **The cycle.** Approach, straight descent, the bench close, lift 50 mm and hold 3 s, clear to 120 mm, carry, lower,
  the bench release, raise, home, judged by truth (grasp, lift, hold, carry, placed, release, home). The set-down
  may move up to 10 mm across the place post so the hand stays 3 mm off it; the report gives the offset.
  After every arm stage the runner waits until the arm stands still.
- **The LEAP's side exit.** Its closed fingertips hang below the block, so the hand slides sideways off its support
  as it lifts, and onto the next one as it lowers.
- **Results.** Distance of the placed block from its target: Robotiq within 0.5 mm, UMI 0.8 mm, LEAP 1.7 mm,
  DEX-EE 2.4 mm, Shadow 3.6 mm, Allegro 4.2 mm. The Shadow's release moves the block 3.9-4.7 mm on Isaac, close to the 5 mm limit.
- **Details:** [LEAP](../status/evidence/r58-leap-arm-transport-2026-12-23/README.md),
  [Shadow](../status/evidence/r58-shadow-arm-transport-2026-12-23/README.md),
  [Allegro](../status/evidence/r58-allegro-arm-transport-2026-12-23/README.md),
  [Robotiq](../status/evidence/r58-robotiq-arm-transport-2026-12-23/README.md),
  [UMI](../status/evidence/r58-umi-arm-transport-2026-12-23/README.md),
  [DEX-EE](../status/evidence/r58-dexee-arm-transport-2026-12-23/README.md).
