# 🤖 Robot Lab — Multi-Robot Simulation & Algorithm Laboratory

The **Elephant Robotics myAGV Pro** is installed in the GUI. Drive screens passed on four backends and Nav2 routes passed on Gazebo and PyBullet. The arm-equipped **myAGV Pro + myCobot Pro630** has bounded joint control, Stop and a watchdog on MuJoCo, PyBullet and Isaac. Both Pro630 variants completed a GUI flange move in MuJoCo Display on `nav_empty`. The separate **Pro630 + F100** variant has CAD-derived finger pads, measured **Open / Close** control and an opening control in millimetres. The F100 completed the short-block GUI fetch in Display on MuJoCo, PyBullet, Isaac and [Gazebo Harmonic](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-fetch-2026-12-20.json), plus Navigation on MuJoCo and [PyBullet](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery). The [F100 can delivery](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-with-encoder-monitoring-on-december-28-and-29) also passed MuJoCo Navigation with continuous encoder checks. Enable experimental workflows for the backend-specific setups. Additional maps and modes remain open. [Guide](docs/tutorials/myagv-pro.md) · [Base and arm evidence](docs/status/evidence/myagv-pro-2026-11-12/README.md) · [PyBullet fetch](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-full-fetch-2026-11-27.json) · [Isaac fetch](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-full-fetch-2026-11-28.json).

[Extending the lab](docs/learn/09-extending-the-lab.md) explains how to add robots, worlds and GUI controls.


A ROS 2 Humble simulation laboratory for composing, launching, and measuring multi-robot workflows across wheeled, legged, humanoid, aerial, marine, and tracked platforms — with a native GUI, typed registry, four physics backends, and an interactive architecture explorer.

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/License-BSD--3--Clause-blue.svg)](LICENSE)
[![Platform: Jetson AGX Orin](https://img.shields.io/badge/Platform-Jetson%20AGX%20Orin-orange.svg)](https://www.nvidia.com/en-us/autonomous-machines/jetson-agx-orin/)

---

## What is Robot Lab?

Robot Lab is a multi-robot simulation and algorithm laboratory. It lets you choose a **robot**, a **world**, a **physics backend**, and **algorithms**, then compose, launch, and measure the result through a unified desktop GUI or the command line.

Instead of wiring simulators, controllers, and planners by hand, you select from a typed registry and the GUI resolves a launch configuration for you. Each robot class keeps its own native controls (Drive, Arm, Hand, Drone, Marine, Gait, Tracks, MOLAR) with explicit Connect/Enable/Plan/Execute gates, so you see exactly what is commanded and what is measured.

**The platform is partial.** Mission evidence applies to the recorded robot, simulator, world and task. See the [current status](docs/status/CURRENT_STATUS.md) for measured and experimental workflows.

The complete official **PAL TIAGo** now appears in the normal robot selector
with base Drive and twelve Mobile arm channels for the torso, arm, fingers
and head. Source mechanics and effort limits are retained. Lab servo and sensor
adapters and importer approximations are declared. Head/torso/arm/finger,
forward, Stop and camera screens pass in MuJoCo, PyBullet and Isaac.
The [RGB-D block fetch](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries)
kept the block upright through withdrawal in MuJoCo, PyBullet and Isaac Sim
Navigation and in Isaac Sim Display. Earlier [traces](docs/status/evidence/v6-tiago-park-2026-12-17/README.md)
show why arm retreat alone could miss a tipped block.
The [upright can](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder)
also reached the far table in Display and Navigation on MuJoCo,
PyBullet and Isaac. Navigation used Nav2 for transit and direct control
for final docking. The Fetch panel shows the handoff and object movement.
[TIAGo guide](docs/tutorials/tiago.md).

TIAGo's MuJoCo **Mobile arm** page supports **Plan targets**, **Plan Home**
and **Plan pose**, followed by a separate **Execute plan**. Copy the
measured tool pose and jog the XYZ target in the robot's base frame. The
planner checks the route against a private snapshot and executes through
the bounded source servos. [Tool-pose workflow](docs/tutorials/tiago.md#move-the-tool-by-xyz-in-mujoco).

Manipulation continuation: native Panda now has an explicit **Run pick / place**
sequence for selected physical boxes and bench supports. Each stage uses the
existing planner/actions and measured custody; full mission acceptance remains
open. Stretch recipes can select **Camera fiducials** for unheld-object reach
targets, or **RGB-D colored boxes** without a printed marker. The installed
unmarked cube variant shares the manipulation-map family. Missing or stale
observations stop the reach; camera methods never fall back to geometry.
[Automatic Panda tasks](docs/tutorials/panda-object-tasks.md) ·
[Camera targets and limits](docs/tutorials/camera-object-targets.md) ·
[Unmarked RGB-D guide](docs/tutorials/rgbd-object-targets.md).

The Hand page also exposes UMI **Lift and hold object** and **Lower to start**.
One pinned source component now grasps, lifts 49 mm, returns to actual support
and releases; normal GUI and additional hand/backend missions remain separate.
[Hand workflow](docs/tutorials/native-hand-controls.md#source-axis-object-transport).

November 14 continuation: the native Panda has **Top / Side / Top + side** grasp
choices and explicit retreat planning; Stretch pick/place recipes have selectable
world-axis approaches. The Arm control column now fits its planning panels.
The official scan/cloud converter is available in an SSD overlay; launch routing
and CI tier fixes preserve the required checks.
[Changes and measured scope](docs/status/takeover-2026-11-14.md) ·
[Panda guide](docs/tutorials/panda_arm.md#select-a-measured-object-and-plan-grasp-stages) ·
[Stretch guide](docs/tutorials/native-object-tasks.md) ·
[Converter guide](docs/tutorials/scan-cloud-conversion.md).

The three Ackermann car variants also have **Park at a map pose** in the Drive
panel: estimated-pose copy, X/Y/heading target, explicit Park/Cancel and error
feedback. Corrections require active Nav2, fresh localization/costmap and an
operator lease. [Parking guide](docs/tutorials/car-parking.md).

November 12: the Vacuum workspace has an **Objects** snapshot gallery and an installed,
experimental four-class camera model with command autofill. It is trained on Gazebo source-primitive
renders; cable misses and shoe false positives remain, and a learned-camera robot mission is unqualified.
Ideal segmentation remains the default. A separate source-native TurtleBot4 cleaning variant is now available in Vacuum Setup with explicit experimental opt-in; one Gazebo zone-clean/dock completed. [Source receipt](docs/status/evidence/counterparts-2026-11-12/README.md). [Camera guide](docs/tutorials/vacuum-camera.md) · [Roadmap](ROADMAP.md).

---

November 12 source extension: **VRX WAM-V H** is installed in the normal GUI with experimental Fortress Marine controls and upstream water-force equations. One source control run measured forward travel and turning; higher missions remain unqualified. **BlueROV2 Heavy** is also installed as an experimental Marine candidate, with one native forward/turn run; source license review remains open. [BlueROV2 guide](docs/tutorials/bluerov2.md) · [WAM-V guide](docs/tutorials/wamv.md).

Source **Robotnik RB-SUMMIT-STEEL** is now in the normal GUI with forward/reverse, strafe and turn control, real sensor delivery, source limits and command autofill. One Gazebo Display screen is measured; higher missions remain experimental. [Summit guide](docs/tutorials/summit-steel.md).

The complete MIT **Light Robotics segmented octopod** is installed with native 27-servo physics and opt-in scripted locomotion in MuJoCo Display. Forward/reverse/turn and command-loss feedback are recorded; velocity tracking is uncalibrated. [Source octopod guide](docs/tutorials/source-octopod.md).

## 🎯 Key capabilities

| Area | What's available |
|------|------------------|
| **Robots** | Bumperbot, Labbot, TurtleBot3/4, Husky, Go2, Go2W, A1, B2, G1 humanoid, Panda/SO101 arms, Stretch, X500 drone, Tethys AUV, amphibious rover, snake, surface vessel, tracked vehicles |
| **Simulators / backends** | Gazebo (gz-sim), PyBullet, MuJoCo, Isaac Sim — each with typed readiness/health/reset contracts |
| **Algorithms** | Global planning, local planning, control, perception, localization, state estimation, sensor fusion — with measured comparisons |
| **GUI** | Native Tkinter control center: Home, Run a robot, category/type filters, live session indicator, Ctrl+K search, right-hand control column (Drive/Arm/Hand/Drone/Marine/Gait/Tracks/MOLAR) |
| **Fleet & swarm** | Queued lift/floor transport, door/dock/RMF routes, aerial formation itineraries (Plan/Execute), concurrent Nav2 missions |
| **Architecture** | Interactive **Learn & diagnose** workspace: 12 diagram views, guided tours, source/tutorial library, ROS graph/QoS discovery |
| **Comparisons** | Measured planner/controller/filter comparisons on shared seeded goals with truth metrics |

---

## 🚀 Quick start

### Prerequisites
- **Ubuntu 22.04** with **ROS 2 Humble** (measured development host: Jetson AGX Orin)
- Workspace built with `colcon` (or `build.bash`)
- Large trial outputs go on the mounted SSD at `/workspace` — source `scripts/ssd_env.sh` before builds/trials
- [Git LFS](https://git-lfs.com), with `git lfs pull` run once after cloning; the robot and room meshes are stored there

### Build & run the GUI

```bash
# Run from the Robot Lab workspace root
source /opt/ros/humble/setup.bash
source install/setup.bash

# (Recommended for trials) point runtime output at the SSD
source scripts/ssd_env.sh

# Launch the native GUI
ros2 run robot_lab_gui robot_lab_gui
```

The GUI opens on **Home**. Nothing is launched, connected, or armed just by opening it.

### Your first workflow (via the GUI)

1. **Run a robot** — pick a robot family + source variant, task, world, and simulator using the Category/Type filters.
2. **Review & launch** — a card describes the setup in plain words ("bumperbot in celisca_floor_1 · Inspect task · Gazebo simulator"). Review the prepared command, then press **Launch session**.
3. **Control & observe** — choose Drive & limits, Arm, Hand, Drone & limits, Marine, Marine missions, Gait, Tracks, or MOLAR from the control selector.
4. **Stop** — use **Stop motion** in the header or **End session** to shut down the owned launch.

The same workflow can start from a terminal.

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=bumperbot simulator:=gazebo map_name:=nav_empty mode:=display
```

## 📚 Tutorials & guides

**New to ROS or robotics?** Start with [Learn Robot Lab from zero](docs/learn/README.md):
eight short illustrated chapters (ROS 2 concepts, networking, robots and sensors,
maps and localisation, planning and control, the robot vacuum inside out, and how
results are measured), with diagrams, figures and animations drawn from the
project's own code.

Then take the [GUI quick tour](docs/tutorials/gui-quickstart.md) and explore by purpose:

| Purpose | Guide | What it covers |
|---------|-------|----------------|
| **Operate a robot** | [GUI workspace](docs/tutorials/gui-workspace.md) | Launch control column, categories/types, limits, sidebar navigation |
| **Ground fleet** | [Fleet facility](docs/tutorials/fleet-infrastructure.md) | Doors/lift, Facility controls, docking, multi-floor transport |
| **Aerial swarm** | [Aerial swarm](docs/tutorials/aerial-swarm.md) | PX4 SITL X500, formation itineraries, Plan/Execute |
| **Marine ROV** | [Marine ROV](docs/tutorials/marine-rov.md) | Buoyancy, thrusters, fins, mission planning |
| **Amphibious rover** | [Amphibious rover](docs/tutorials/amphibious-rover.md) | Sprung wheels/propellers, shore round-trips, RGB-D mapping |
| **Legged policies** | [Go2 policy](docs/tutorials/go2.md) / [Legged policies](docs/tutorials/legged-policies.md) | MuJoCo/Isaac/Gazebo walks, stance, command loss |
| **Arm & hand** | [Native Panda](docs/tutorials/panda_arm.md) / [Native hand controls](docs/tutorials/native-hand-controls.md) | Plan/Execute, grasp, teach-replay |
| **Wheeled / tracked** | [TurtleBot3](docs/tutorials/turtlebot3.md) / [TurtleBot4](docs/tutorials/turtlebot4.md) / [Tracked vehicle](docs/tutorials/tracked-vehicle.md) | Drive, SLAM, navigation per backend |
| **Robot vacuum** | [Robot-vacuum cleaning system](docs/tutorials/robot-vacuum.md) / [How it works](docs/learn/07-robot-vacuum-inside.md) | Rooms, zones, spot, no-go areas, dock, recharge, schedules, history |
| **Numerical APIs** | [Learning index](docs/tutorials/index.md) | Perception, planning, localization, state estimation, sensor fusion |
| **Measured comparisons** | [Comparison tutorials](docs/tutorials/README.md#measured-comparisons) | Global/local planning, control, sensor fusion, perception, localization, state estimation |

All tutorials live in [`docs/tutorials/`](docs/tutorials/). Each guide states its exact working scope and limits — a tutorial existing does not mean every mission is qualified.


## 🏗️ Architecture

Robot Lab composes at three scales:

```mermaid
flowchart LR
    User[Learner / operator] --> GUI[Native GUI or CLI]
    GUI --> Config[Profiles & typed registry]
    Config --> Launch[Resolved launch / session]
    Launch --> Engine[Physics backend]
    Launch --> Stack[ROS algorithm / control stack]
    Engine -->|measurements / clock / TF| Stack
    Stack -->|bounded owned commands| Engine
    Engine --> Measure[Independent observed outcomes]
    Stack --> Measure
    Measure --> Artifacts[Artifacts / reports / support ledger]
    Artifacts --> GUI
```

**Containers:** GUI, registry/resolver, bringup, model/world assets, backend adapters, ROS estimation/planning/control, workload producers, and status/artifact tools.

**Components:** each topic/action/TF edge traces to its source module. The interactive atlas (in **Learn & diagnose → Architecture & learning**) has 12 clickable views with source-linked inspectors. A static dependency is not a ROS connection; an observed ROS connection is not proof of mission success.

Read the full [architecture overview](docs/architecture/overview.md) and [networking guide](docs/architecture/networking.md) for domains, QoS, frames, and transport boundaries.

## 📊 Current status (November 2026)

**The platform and extension are partial.** Tests, counts, and catalog rows do not qualify robot missions.

### Measured and delivered

- Tethys AUV curved routes and geometry-only saved-map relocalization in the textured Gazebo tank. [Relocalization receipt](docs/status/evidence/r105-auv-geometry-reloc-2026-11-20/README.md).
- Low-relief terrain adaptation — octopod travel/hold on all four backends (Gazebo, PyBullet, MuJoCo, Isaac)
- Concurrent independent Nav2 missions in a shared facility world
- Bounded lift/floor queue with explicit interlocked recovery (empty-car recovery measured)
- One-command Bumperbot L0→L1→L0 floor round-trip (324.259 s measured)
- Unladen MOLAR Open-RMF L0→L1→L0 and a separate 0.5 kg loaded boarding trial. [Lift round trip](docs/status/evidence/r11-molar-rmf-return-2026-11-20/README.md) · [cargo evidence](docs/status/evidence/r11-molar-fleet-cargo-2026-11-20/README.md).
- Single-drone route flight in Gazebo and the PX4 MuJoCo plant. Two X500s have measured range-reference formation. [Drone flight evidence](docs/status/evidence/drone-moving-2026-11-13/README.md) · [Swarm roadmap](ROADMAP.md#r103--swarm-robotics).
- The X500 passed the manual Gazebo GUI screen in 19 distinct sampled worlds by November 28. The `small_warehouse` trial armed and stayed on the ground. [Earlier screen](docs/status/evidence/v5-px4-worlds-2026-11-21/README.md) · [Terrain Heightfield rerun](docs/status/evidence/v5-px4-worlds-2026-11-21/terrain-heightfield-gui-2026-11-27.json) · [Additional worlds](docs/status/evidence/v5-px4-more-worlds-2026-11-28/README.md).
- GUI redesign: Home, Ctrl+K search, dark theme, right-hand control column, live session indicator
- The URDF Panda can use the overhead RGB-D camera to place parts with mesh feet. Both the [arch and octagon](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md) passed on all four simulators. The [arm panel guide](docs/tutorials/urdf-arm-pick-place.md#diagnose-a-camera-rejection) explains how to replay a rejected frame.
- The URDF Franka Panda completed camera-guided cube pickup and release in the fixed-arm workcell on MuJoCo in 26.52 s and PyBullet in 39.74 s. [Arm guide](docs/tutorials/urdf-arm-pick-place.md#pick-the-cube-with-the-workcell-camera).
- The URDF Franka Panda placed the [stepped compound part using RGB-D](docs/status/evidence/r57-stepped-rgbd-2026-12-17/README.md) in MuJoCo and PyBullet and both [mesh-foot parts](docs/status/evidence/r57-mesh-payload-2026-12-07/README.md) on all four simulators. The original Stretch used its head camera to pick up the cylinder and return it to the Pickup bench in MuJoCo. [Panda receipt](docs/status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-place-2026-11-28.json) · [Stretch receipt](docs/status/evidence/r59-stretch-camera-2026-11-27/gui-camera-pick-supported-release-2026-11-28.json).
- Original Stretch completed three full MuJoCo GUI deliveries on the Mobile manipulation lab cylinder variant. Each run picked from the head camera, transported the cylinder through Nav2, released it onto the Delivery bench, and retracted the arm. [Loaded delivery receipt](docs/status/evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run1-2026-11-28.json) · [Placement controls](docs/tutorials/native-object-tasks.md#build-a-task).
- The F100 completed a [PyBullet delivery with map approach and laser docking](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-localized-delivery) in the open room. MuJoCo Navigation completed a [can delivery](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-in-the-walled-room) in the walled room. [Try the short-can workcell](docs/tutorials/myagv-pro.md#try-the-short-can) under **Mobile fetch lab**. In Navigation, **Mobile arm** shows the map transform age and switches to the measured laser edge during docking. [Read the approach guide](docs/tutorials/myagv-pro.md#check-table-alignment-in-navigation).
- The Pro630 + F100 completed the short-block GUI fetch in Display on all four backends and Navigation on MuJoCo and PyBullet. On December 20 Gazebo Harmonic and Isaac lifted the 40 g block 46.2 and 47.7 mm respectively, placed it on the delivery table and withdrew without shifting it. For PyBullet Navigation, start with **Mobile fetch lab → Short block for F100 · walled room**. Both rooms passed the [December 21 comparison](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#december-21-pybullet-navigation). The handoff scan showed 19.6 mm of AMCL error in the walled room and 128.7 mm in the open room. [Overhead RGB-D pickup](docs/tutorials/myagv-pro.md#measure-the-pickup-with-the-overhead-camera) completed [both Navigation rooms on PyBullet](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-open-room-delivery) and [both Navigation rooms plus walled Display on MuJoCo](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-mujoco). [Isaac open-room Display](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-isaac) also completed a camera-guided delivery after the arm corrected its alignment. [Gazebo Harmonic Display](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-gazebo-harmonic) used three overhead frames, lifted the block 45.2 mm and verified withdrawal in the open room. The [MuJoCo laser docking run](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#laser-docking-in-navigation) used the table edge to steer the last 12 cm and verify each stop. The latest Navigation controller also follows the edge while reversing. The approach before the edge becomes visible still uses simulator feedback.
- Measured planner/local-planning/control/sensor-fusion/perception/localization/state-estimation comparisons (partial — R7/R9.2 remain open)

### Implemented, awaiting live qualification

- Fleet navigation goals use acknowledged floor maps, with the active floor shown in the GUI. [Fleet guide](docs/tutorials/fleet-infrastructure.md).
- TIAGo loaded fetch checks both costmaps before Nav2 transit and retains its payload footprint through an interrupted carry. Its Isaac gripper uses compliant linked jaws. [TIAGo guide](docs/tutorials/tiago.md).
- **Arm pick-and-place lab → Cylinder on its side** has source Panda planning checks for the diameter grasp and supported placement. [Arm guide](docs/tutorials/urdf-arm-pick-place.md#pick-a-cylinder-on-its-side).

### What remains

- Loaded MOLAR lift round trip and the two-member floor/parking campaign
- Per-model/backend terrain and higher-mode acceptance (hexapod, centipede)
- Occupied lift recovery and three- or four-drone formation routes
- Wider SDK conflict/contact/loss, calibrated energy scheduling
- Large-world MuJoCo real-time factor and repeated map/navigation missions
- Full original roadmap acceptance (R6–R9)

See the [machine-readable ledger](docs/status/platform-status.yaml), [current status](docs/status/CURRENT_STATUS.md), [roadmap](ROADMAP.md), and [remaining-work guide](docs/REMAINING_WORK_GUIDE.md) for exact scopes, owners, and acceptance criteria.

## 🧭 How the project is organized

```
Robot Lab/
├── src/                          # ROS 2 packages (25 core + discovered)
│   ├── robot_lab_gui/            # Native Tkinter control center
│   ├── robot_lab_bringup/        # Launch files and algorithm dispatch
│   ├── robot_lab_navigation/     # Nav2 integration and robot footprints
│   ├── robot_lab_maps/           # Map/world generation (car course, terrain, aerial)
│   ├── robot_lab_mujoco/         # MuJoCo backend adapter
│   ├── robot_lab_pybullet/       # PyBullet backend adapter
│   ├── robot_lab_isaac/          # Isaac Sim backend adapter
│   ├── robot_lab_adapter/        # Robot-class adapters (firmware, BHL, PX4 offboard…)
│   ├── robot_lab_algorithms/     # Planning/control/estimation algorithms + runtime nodes
│   ├── robot_lab_registry/       # Typed catalog + resolver + validation
│   ├── robot_lab_utils/          # Shared geometry, alignment, odometry helpers
│   ├── robot_lab_robots/         # Robot model definitions (15 cataloged)
│   └── …
├── docs/                         # Status, architecture, tutorials, guides
│   ├── architecture/             # System design, networking, glossary, interactive guide
│   ├── learn/                    # Beginner course with figures (make_figures.py)
│   ├── status/                   # Machine ledger, current status, deliveries, evidence
│   └── tutorials/                # Operator guides and measured comparisons
├── ROADMAP.md                    # The single goal list: priorities, how-to, acceptance
├── AGENTS.md / docs/AGENT_HANDOFF.md   # Agent working protocol
├── LICENSE                       # BSD-3-Clause
└── LICENSES/third-party-notices.md   # Imported asset and library notices
```

Third-party components retain their own licenses; the repository license does not relicense vendored code, meshes, or optional integrations.

## 🛠️ Contributing

Work directly on `master`. Before changing shared files:

1. Read [AGENTS.md](AGENTS.md) and [docs/AGENT_HANDOFF.md](docs/AGENT_HANDOFF.md)
2. Check the [ledger](docs/status/platform-status.yaml) and claim one task
3. Preserve other agents' work and the independently owned occupancy/terrain lanes
4. Run the stated acceptance checks; update evidence, ledger, roadmap, and tutorials together
5. Do not promote a feature to "integrated/qualified" merely because imports or schema checks pass

Tests: `scripts/test_tiers.sh fast` (source/numerical/configuration contracts) — does not execute robot missions.

## 📄 License

BSD-3-Clause. See [LICENSE](LICENSE) and [third-party notices](LICENSES/third-party-notices.md).

---

*Built and measured on ROS 2 Humble / Jetson AGX Orin. Large runtime artifacts belong on the `/workspace` SSD — see [docs/STORAGE.md](docs/STORAGE.md).*
