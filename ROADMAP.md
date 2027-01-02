# Robot Lab roadmap

**This is the project's single goal list.** Every task, goal and piece of
remaining work is here, in one format, in priority order. Updated 2026-11-14.

- **Status and numbers** (what was measured, when, with which revision) are in
  [current status](docs/status/CURRENT_STATUS.md) and the evidence folders it links.
- **The ledger** [platform-status.yaml](docs/status/platform-status.yaml) mirrors
  each task's state and owner for the GUI. Change it together with this file.
- **History:** the roadmap and checklist before this restructuring are kept unchanged in
  [archive/ROADMAP-2026-11-10.md](docs/status/archive/ROADMAP-2026-11-10.md) and
  [archive/CHECKLIST-2026-11-10.md](docs/status/archive/CHECKLIST-2026-11-10.md).
  The old checklist page now points here.

Task IDs (R0.1 … R14.1, P1 … P8) are unchanged. Code, tests and evidence cite
them, so never renumber a task. Add new work as a new ID.

---

## 1. How to work on this roadmap

### Priority: implementation first

The user's standing instruction is **implement everything that is missing
first, then test and validate**. So the roadmap has two queues:

1. **[Implementation queue](#3-implementation-queue)**: missing code,
   controllers, GUI workflows, models and integrations. Work this queue first,
   top to bottom.
2. **[Validation queue](#4-validation-queue-after-implementation)**: repeats,
   matrices, comparisons, clean-host and release checks. These start after the
   implementation queue, or when a validation owner is assigned. No owner is
   assigned yet.

What still counts as implementation work, not validation:
- build fixes;
- the focused checks that show a new feature runs;
- Stop, limits, watchdogs and command-loss handling.

What counts as validation: anything that only repeats or widens measurements
of code that already exists.

### Rules every agent follows

- Read [AGENTS.md](AGENTS.md), [the handoff](docs/AGENT_HANDOFF.md) and the
  task's section below. Claim the task in the ledger (`owner`) before changing
  shared files. Preserve work owned by others.
- Work on `master`; no new branches or worktrees. Commit when the user allows it.
  Other agents commit at the same time, so stage only your own files.
- Large files (checkouts, builds, logs, bags, assets) go on `/workspace`. First
  `source scripts/ssd_env.sh`, and read [Storage](docs/STORAGE.md).
- **One simulation at a time.** Don't run builds or tests while a recorded
  simulation is running. Keep `ROS_DOMAIN_ID` at or below 232 (CycloneDDS
  fails above that on this host).
- Python packages are installed as copies: rebuild with `colcon build
  --packages-select <pkg>` after every edit, before any run.
- Reuse existing controllers, generators, source pins and GUI patterns.
  **Prefer an open-source robot or world over a self-made one** (see R14.1).
  Pin its revision and record its license.
- Evidence: record robot, map, simulator, task, revision, source hashes,
  commands, raw traces and **every failure**. A unit test, a process exit, a
  catalog count or an action's success flag does not prove a robot mission.
- When you finish a step:
  1. update this file (the task's *Have* and *Remaining*);
  2. update the ledger;
  3. update [current status](docs/status/CURRENT_STATUS.md) with the measurements;
  4. update the GUI-visible status, if it changed.

  A task becomes `done` only when its *Done when* is met. Never weaken a
  threshold to close a task.

### Task format

Every task below has the same fields:

| Field | Meaning |
|---|---|
| **State** | `done`, `partial` (useful work exists, acceptance not met), `not started`, `blocked` |
| **Priority** | `I<n>`: place in the implementation queue. `V<n>`: place in the validation queue |
| **Depends on** | Tasks whose results it needs |
| **Goal** | What the finished task gives the user |
| **Have** | What exists now, with links |
| **Remaining implementation** | Missing code or integration (do these first) |
| **How to do it** | Steps, files and entry points for the next agent |
| **Done when** | Acceptance |
| **Validation later** | Measurements that wait for the validation queue |

---

## 2. Project goal

A reproducible ROS 2 Humble lab for learning and comparing robotics
algorithms on many robot types, in 2D and 3D worlds, on four simulators
(Gazebo Fortress/Harmonic, MuJoCo, PyBullet, Isaac Sim), driven from one GUI
and one CLI. Robot, simulator, world, scenario and the seven algorithm
categories are chosen independently **where their physical and data contracts
are compatible**.

The goal is complete when all of these have evidence:
- Every robot class has working launch, control, sensing, Stop/reset and
  recorded missions in its suitable modes: two differential bases, a quadruped,
  a humanoid, a multirotor, four-wheel cars (Ackermann, rear-steer,
  anti-Ackermann, 4WS, mecanum), arms, hands, mobile manipulators, fleets and
  swarms, marine, multi-leg and other forms, the MOLAR family, the robot vacuum.
- Each algorithm category (perception, localization, state estimation, sensor
  fusion, global planning, local planning, control) has five distinct,
  correct, runnable methods and fair, reproducible comparisons.
- Worlds have verified geometry, resets and seeds. Terrain, stairs, aerial,
  moving-obstacle and degraded-sensor tasks exist. A 2D projection is not a 3D map.
- One resolved experiment manifest drives both CLI and GUI. Results measure
  success, contacts, time, path quality, clearance, estimation error, compute,
  real-time factor and effort, with truth kept separate from estimates.
- Every advertised robot/simulator/mode combination has its own evidence, and
  a clean machine can reproduce the comparisons.

Physical hardware (R9.4) is optional and separate from a simulation release.

---

## 3. Implementation queue

Work top to bottom. Each line links to its task.

| Order | Task | Remaining implementation (short) | State |
|---|---|---|---|
| I0 | [R14.2](#r142--elephant-robotics-myagv-pro) myAGV Pro | Done: Gazebo source variant plus portable roller variant driving in MuJoCo, PyBullet and Isaac; Nav2 measured in Gazebo and PyBullet | implemented |
| I0a | [R14.3](#r143--elephant-myagv-pro-mobile-manipulator) Elephant mobile manipulator | F100 short-block GUI delivery measured in Display on all four simulators and Navigation on MuJoCo and PyBullet. Both Navigation workflows hand off to direct docking. Both open-room camera deliveries used beam AMCL. MuJoCo laser docking completed in both rooms with verified withdrawal. PyBullet delivered in the open room with map approach and laser docking. MuJoCo delivered the short can on two revisions, including scan-based placement. PyBullet Navigation delivered it again using an RGB-D and encoder footprint after an earlier failed repeat. MuJoCo, Isaac and PyBullet Display delivered it. MuJoCo Navigation also confirmed the camera-derived footprint and continuous encoder carry. Gazebo run 10 passed lift and lost left contact during carry. Run 11 stopped before closure. Runs 12 and 13 lost contact during lift, including the bounded load feedback trial. [Run 14 at 2000 Hz](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-display-can14-2026-12-31.json) stopped on stale alignment samples before lift. [Run 15](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-display-can15-2026-12-31.json) aligned but timed out during closure. [Run 16](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-display-can16-2027-01-02.json) lost its alignment window before closure. Check run 17 with the corrected clock and the smaller bilateral squeeze increments. Expand coverage across backends ([results](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery)) [PyBullet localization](docs/status/evidence/r143-pro630-f100-2026-11-20/pybullet-localization-2026-12-30.json) lost two map server replies. [Can 9](docs/status/evidence/r143-pro630-f100-2026-11-20/pybullet-nav-can9-2026-12-30.json) completed delivery and withdrawal after both startup probes. | partial |
| I0b | [R14.4](#r144--contributor-integration-course) Integration guide chapters | Done 2026-11-13: beginner course part 2 (chapters 9–12) in docs/learn and the GUI docs library; clean-host walkthrough remains | implemented |
| I1 | [R13.2](#r132--vacuum-carpets-and-mopping) Vacuum carpets and mopping | Done 2026-11-10 (Gazebo mop + rug run passes) | implemented |
| I2 | [R13.3](#r133--vacuum-camera-obstacle-recognition) Vacuum camera obstacles | Done-when met (ideal and learned). 11-17 retrain 3 installed (fewer pet/cable false positives, pet recall 54 → 60 %); learned zone job passes again (0 contacts, 0.286 m). 12-07: the remaining sock false positives were part boxes of real socks (localisation, none phantom); a compact-class part-box rule cuts them 6 → 1 and 17 → 6 on held-out sets, learned mission 2/2 ([round](docs/status/evidence/r133-part-boxes-2026-12-07/README.md)); repeats/held-out room are V1 | implemented |
| I3 | [R14.1](#r141--open-source-counterparts-for-self-made-robots) Open-source robots | Initial source-search/integration pass complete: TurtleBot4, WAM-V, Summit-STEEL and source octopod measured; BlueROV2's licence is resolved (2026-12-09: meshes from the model author's MIT `blue` repository, geometry-checked identical; SDF under its package.xml MIT) and it passed the lab ROV probe with strafe and descent 3/3 on Gazebo ([round](docs/status/evidence/v7-bluerov2-2026-12-09/README.md)) | implemented; acceptance partial |
| I4 | [R6.7](#r67--terrain-generation-gui-and-four-backend-conversion) Terrain GUI | Done 2026-11-13: Worlds → Terrain page, procedural/raster sources with manifest, support height measured on all four (Isaac included) | implemented |
| I4a | [R14.5](#r145--robot-status-markers-in-the-gui-selectors) Robot status markers | Done 2026-11-13: ● measured / ◐ experimental / ○ display only / ✕ unavailable plus mode letters in both robot lists, from recorded evidence | implemented |
| I4b | [R6.8](#r68--real-world-area-import-from-a-globe) Real-world area import | Done 2026-11-13: globe picker (CesiumJS + OSM), Terrain Tiles + OSM buildings/roads/trees/water, SUMO people/traffic; support and roof heights measured on four simulators | implemented |
| I5 | [R5.11](#r511--drone-moving-obstacles-and-other-drone-backends) Drone moving obstacles | Done 2026-11-13: Kalman tracks, predicted sweeps, walkway look-both-ways and overflight, evasion, sensor-loss hold/land, EKF heading/height gate; 2 passing flights past walkers (Gazebo); PX4 + MuJoCo plant: takeoff, 5 m route and landing | implemented |
| I6 | [R5.9](#r59--mobile-manipulators) Mobile manipulation | [Loaded room crossing](docs/status/evidence/r59-loaded-passage-2026-12-29/README.md) now uses FollowPath and verifies both costmaps at entry and exit. Stretch 3 passed on PyBullet and Isaac. TIAGo passed on both and [MuJoCo](docs/status/evidence/r59-loaded-passage-2026-12-29/fine-tiago-mujoco.json) with a 2.5 cm local grid. A second MuJoCo crossing passed but placement failed. The first elbow-seed trial aborted at the doorway. The room AMCL trial also stopped at the doorway. The [recorded repeat](docs/status/evidence/r59-loaded-passage-2026-12-29/costmap-tiago-mujoco.json) delivered and withdrew without controller warnings. Compare the next failure against that bag and identify the placement seed. GUI entries identify simulator-assisted docking. The [22 indexed attempts](docs/status/evidence/r59-loaded-passage-2026-12-29/README.md#january-1-evidence-reconciliation) include six deliveries. The first opt-in TIAGo laser trial stalled during Nav2 startup. [Recorded scans](docs/status/evidence/r59-loaded-passage-2026-12-29/README.md#tiago-edge-fits-from-recorded-scans) fit 160/160 stopped and 33/33 moving samples near the tables. Check the live Cyclone DDS retry on MuJoCo. TIAGo [RGB-D block deliveries](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries) passed through chassis withdrawal in MuJoCo, PyBullet and Isaac Navigation and Isaac Display. The new 150 mm retreat addresses [19 earlier falls](docs/status/evidence/v6-tiago-park-2026-12-17/README.md). The original Stretch completed the full loaded delivery in the normal MuJoCo GUI 3/3 on 2026-11-28: camera pickup, stow, 1.2 m loaded Nav2 transit with both costmaps acknowledging the outline and both pads loaded (at least 0.72 N), placement and supported release on the named delivery bench, retreat; base 0.078-0.090 m from the goal ([runs](docs/status/evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run1-2026-11-28.json)). Direct URDF fetch legs now check heightfield grade and edge clearance. **2026-12-19:** the Stretch 3 runs on PyBullet and Isaac from Hello Robot's official URDF (`asset_hello_stretch3`, experimental): drive and the normal-GUI arm check (lift, telescope jog, Home, Stop) pass on both; one Nav2 seed on nav_obstacle passed on Isaac and failed goal B on PyBullet (0.35 m) ([receipt](docs/status/evidence/r59-stretch-urdf-2026-12-19/README.md)); its side-reach pick and place passed 3/3 on PyBullet and Isaac and from the GUI ([grasp](docs/status/evidence/r59-stretch-grasp-2026-12-19/README.md)), and its mobile fetch passed 3/3 on each in Display and 3/3 on each with Nav2 transit in the walled fetch lab. **12-20:** with camera object poses (a head D435i look, three agreeing RGB-D frames) the Stretch 3 fetch passed 3/3 on PyBullet and 3/3 on Isaac and once with Nav2 on each, the estimate 0.5-2.2 mm from truth; the pick node now subscribes to the camera only while looking, which had halved PyBullet's speed ([camera](docs/status/evidence/r59-stretch-grasp-2026-12-19/README.md#camera-object-poses-33-pybullet-33-isaac-and-with-nav2-on-each-resultsfetch-rgbd)). **12-20:** camera fetches measure the held block again with the gripper D405 before the place: the D405 is the new PyBullet/Isaac wrist camera (`sensor_config` `wrist_camera_*`, rendered only for subscribers), the grasp sits 35 mm above the block's centre so the D405 sees its top face, and a finger-hidden edge is completed from the open edge. Display 3/3 on PyBullet and 3/3 on Isaac; with Nav2 in the walled lab 1/1 on Isaac and 3/3 on PyBullet after the hidden-edge fix (three earlier PyBullet tries failed: one Nav2 abort, two rejected held fits); held fit 0.3-4.7 mm from truth, placed 0.4-6.4 mm from the plan ([held look](docs/status/evidence/r59-stretch-held-look-2026-12-20/README.md)). **12-24:** the camera fetch with Nav2 transit passed 3/3 on PyBullet and 3/3 on Isaac in the open fetch lab with a beam-model AMCL overlay ([open lab](docs/status/evidence/r59-stretch-open-nav2-2026-12-24/README.md)). **12-25:** the Stretch 3 carried the block over uneven ground (35 mm, 4 degrees) 4/4 on PyBullet and 4/4 on Isaac; TIAGo stopped at the foot of the rise on all three simulators and now refuses such ground before moving ([uneven ground](docs/status/evidence/r59-uneven-fetch-2026-12-25/README.md)). With Nav2 driving, 3/3 on each, and Nav2's paths are now checked for slope before the base moves ([Nav2](docs/status/evidence/r59-uneven-nav2-2026-12-25/README.md)). Docking without the simulator's pose, maps on those backends, general perception and additional backend planners remain | partial |
| I7 | [R5.7](#r57--manipulators-and-motion-planning) Arms | URDF Panda cube pickup across all four backends, upright cylinders on MuJoCo/PyBullet/Gazebo, and stepped rigid compound pickup and release on MuJoCo (11-28). UR5/UR10/YuMi joint control runs on Gazebo. MuJoCo imports and plans for authored convex mesh compounds with a primitive pinch surface. MuJoCo, PyBullet and Isaac GUI pick and place of convex and concave (CoACD parts) mesh-foot parts 3/3 each per backend (12-07). Gazebo Fortress also completed three octagonal placements and one arch placement through the GUI (12-09 and 12-17). Camera-guided stepped part with rectangular foot measured on [MuJoCo and PyBullet](docs/status/evidence/r57-stepped-rgbd-2026-12-17/README.md). The [mesh-foot camera task](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md) passed for both parts on all four simulators. A [can lying on its side](docs/status/evidence/r57-can-side-2026-12-24/README.md) passes 3/3 on all four (12-24). The cube and an [off-centre part](docs/status/evidence/r57-repeat-offcentre-2026-12-24/README.md) each make ten moves to random targets on all four, 80/80 within 10 mm and 5 degrees (12-24). The [Robotiq 2F-85 on the FER](docs/status/evidence/r57-robotiq-pick-place-2026-12-24/README.md) makes the same ten cube moves on all four, 40/40 (12-24). The [YuMi's right arm](docs/status/evidence/r57-yumi-pick-place-2026-12-24/README.md) does too, 40/40 (12-24). So does the [UMI gripper on the FER](docs/status/evidence/r57-umi-pick-place-2026-12-25/README.md), 70/70 with four seeds on Gazebo (12-25). The wider [Robotiq 2F-140 on the FER](docs/status/evidence/r57-robotiq140-pick-place-2026-12-26/README.md) places a cube and a 100 mm box 10 of 10 times each on MuJoCo and Isaac, 9 of 10 on PyBullet and 0 on Gazebo; one of the four repeats passed (PyBullet cube). [Compound parts on four more arms](docs/status/evidence/r57-compound-arms-2026-12-26/README.md) passed 27/32. Camera-guided rounds passed 14/20 and two-table rounds 8/12. Remaining work includes other fixtures and coupled mechanisms | partial |
| I8 | [R5.8](#r58--robot-hands-and-grippers) Hands | Done-when met 11-19: normal GUI grasp → lift 5 cm → hold → return → supported release passes for Robotiq 2F-85 (both variants, support stage), UMI (source axis) and DEX-EE (synthesized tripod, 2/2); parallel-jaw measured in R5.7/R5.9. 11-20: new Wonik Allegro and Shadow Hand (coupled tendons) pass the same cycle (2/2 each). 12-10: the Allegro also runs on PyBullet and Isaac, from the dex-urdf URDF (MIT; hand files BSD-3, SimLab) on a lab bench lift (`asset_allegro_bench`, fixture `allegro_bench`) through the shared articulation interface: grasp, 5 cm lift, 3 s hold, set down and release judged by truth, PyBullet 3/3 and Isaac 3/3 with a two-stage close (fingers, then thumb); the Isaac runtime now places joints whose range excludes zero at their contract home, which also lets the Kinova start clean on Isaac ([round](docs/status/evidence/r58-allegro-urdf-2026-12-10/README.md)). 12-17: the LEAP hand (dex-urdf, MIT) joins it on the shared bench (`hand_bench`; `asset_leap_bench`, fixture `leap_bench`, a 40 mm block): PyBullet 3/3, Isaac 2/3. On Isaac the folding fingers press on the thumb in every run (self-contact that the PyBullet design did not reproduce); one run tripped the articulation bound on the thumb roll and stopped ([round](docs/status/evidence/r58-leap-urdf-2026-12-17/README.md)). 12-19: an offline grasp that holds the Allegro block flatter on PyBullet (3/3 at 0.075 rad) failed on Isaac (0/3), so the December grasp stays; static collision shapes do not explain the Isaac differences ([round](docs/status/evidence/r58-allegro-grasp-margin-2026-12-19/README.md)). 12-20: that grasp is now PyBullet's declared Allegro grasp, and Isaac keeps the December grasp (`allegro_bench.grasp_stages`). PyBullet 3/3 at hold tilt 0.076-0.079 rad (was 0.12-0.14, limit 0.15), Isaac 3/3 at 0.051-0.054, both under the stricter settled-release cycle ([round](docs/status/evidence/r58-isaac-self-collision-2026-12-20/README.md#allegro-a-pybullet-grasp-with-margin)). 12-20: the LEAP grasp was designed with Isaac in the loop and passes Isaac 3/3 and PyBullet 3/3. Isaac has its own declared grasp: fingers to 1.7, thumb rolled 0.3 (`leap_bench.grasp_stages`). The Isaac thumb push was the 1.85 grasp driving the block into the thumb, not finger-thumb contact: the December 17 "in the air" probe ran at lift 0, on the block, and Isaac imports without self-collision ([round](docs/status/evidence/r58-isaac-self-collision-2026-12-20/README.md)). 12-21: the Shadow Hand (dex-urdf E3M5 right, Apache-2.0) joins them on the bench (`asset_shadow_bench`, fixture `shadow_bench`, a 30 mm block): PyBullet 3/3, Isaac 0/3. The PyBullet grasp is a pre-shaped tripod (first and middle fingertips against the thumb). It needs 400 Bullet solver iterations: at the default 50, the light finger chain sagged 0.6-0.9 rad. On Isaac the grasp closes but never lifts the block: the finger servos sag (J2 0.27-0.29 rad at Home) and the thumb does not load the block. 13 Isaac candidates failed, and an Isaac grasp remains. Also fixed: Bullet's massless-frame option gave a bench's empty `world` root a mass, so the whole hand fell freely in the lab ([round](docs/status/evidence/r58-shadow-urdf-2026-12-21/README.md)). 12-21 later: the Isaac sag was PhysX not converging on the light finger chain; with a declared joint armature (`isaac_joint_armature`, the Menagerie Shadow's 0.0002 kg m²) every joint holds Home, and with its own grasp (thumb tip flexed to 0.05, `shadow_bench.grasp_stages`) the Shadow passes Isaac 3/3 (tilt 0.039-0.042 rad, release 2.8-3.0 mm); PyBullet 3/3 ([round](docs/status/evidence/r58-shadow-isaac-hold-2026-12-21/README.md)). 12-21 arm transport: the bench Allegro rides on the Franka FER arm, built from franka_description's own data (Apache-2.0; `asset_allegro_fer`, fixture `allegro_fer_transport`), through a lab adapter plate that keeps the bench grasp's pose; a new planner (`hand_transport`) picks the block off one post, carries it 0.3 m and sets it on another: PyBullet 3/3 (placed 1.1-1.2 mm from target, release 1.8-2.0 mm), Isaac 0/1 (lifts and carries, but the bench Isaac grasp's middle finger hooks below the block and no set-down onto a post clears it) ([round](docs/status/evidence/r58-arm-transport-2026-12-21/README.md)). 12-23: the LEAP rides on the FER with one grasp for both backends (Isaac 6/6, PyBullet 3/3, [round](docs/status/evidence/r58-leap-arm-transport-2026-12-23/README.md)) and the Shadow on a UR10e (Isaac 7/7, PyBullet 3/3, release 3.9-4.7 of 5 mm on Isaac, [round](docs/status/evidence/r58-shadow-arm-transport-2026-12-23/README.md)), after the transport runner learned to wait until the arm stands still; the PyBullet LEAP and Allegro were 2-5 kg too heavy (Bullet's 1 kg per empty link) and pass again 3/3 at their source mass ([round](docs/status/evidence/r58-hand-source-mass-2026-12-23/README.md)). 12-23 later: the Allegro transport passes Isaac 3/3 and PyBullet 3/3 with a grasp that puts nothing under the block, after the runner learned to keep its heartbeat while it plans ([round](docs/status/evidence/r58-allegro-arm-transport-2026-12-23/README.md)). The GUI's Mobile arm page runs the transport (Block transport). 12-23 night: the Robotiq 2F-85, from Robotiq's own description (BSD-3-Clause), passes the bench cycle PyBullet 3/3 and Isaac 3/3; Isaac first passed 2/3 because PhysX let the light linkage give way, fixed with a declared joint armature ([round](docs/status/evidence/r58-robotiq-urdf-2026-12-23/README.md)). On the FER it passes the transport PyBullet 3/3 and Isaac 3/3 ([round](docs/status/evidence/r58-robotiq-arm-transport-2026-12-23/README.md)). 12-23 late: the UMI gripper (MuJoCo Menagerie, MIT; sliding fingers) passes the bench cycle PyBullet 3/3 and Isaac 3/3 once the Isaac spawner accepted a slide's armature in kg ([round](docs/status/evidence/r58-umi-urdf-2026-12-23/README.md)), and the FER transport PyBullet 3/3 and Isaac 3/3 ([round](docs/status/evidence/r58-umi-arm-transport-2026-12-23/README.md)). The DEX-EE (MuJoCo Menagerie, Apache-2.0; 12 joints, a tripod grasp) passes the bench cycle PyBullet 3/3 and Isaac 3/3 ([round](docs/status/evidence/r58-dexee-urdf-2026-12-23/README.md)) and, on a UR10e because it is too heavy for the FER, the transport PyBullet 3/3 and Isaac 3/3 ([round](docs/status/evidence/r58-dexee-arm-transport-2026-12-23/README.md)). Every bench hand now runs on both URDF backends. The Stretch 3 grasps on PyBullet and Isaac since 12-19 (I6) | implemented |
| I9 | [R10.2](#r102--fleet-management-and-open-rmf) Fleet / Open-RMF | Done 2026-11-14: shared-zone reservations (map passages, doors, docks), cycle breaker, recovery drive-out, RMF energy from a drivetrain calibration; two crossing runs pass (native and RMF). 11-18: doors, docks and energy without a lift (`fleet_ward`: door crossing, docking and charging pass). Larger fleets are V7 | implemented |
| I10 | [R10.3](#r103--swarm-robotics) Swarms | Done 2026-11-14: ROS2swarm port of per-member scan-only behaviours, scan-sensed cooperative coverage, ground/air member-loss replanning; dispersion and coverage-with-loss measured; aggregation gathers three Bumperbots in `swarm_arena` (11-18); 3–4 drone flight is validation | implemented |
| I11 | [R10.5](#r105--underwater-worlds-sensing-slam-and-navigation) / [R10.4](#r104--underwater-robots-and-controllers) Marine | Done 2026-11-14: MuJoCo ROV plant (ported Fortress water forces; matches Gazebo), damping-based current feedforward (1 cm drift in 0.1 m/s), volumetric and current-aware AUV routes (unit-tested). 11-18: PyBullet ROV plant matches MuJoCo (surge 1.041 vs 1.030 m). 11-19: Tethys AUV on MuJoCo (cruise matches Gazebo, turn 0.86 vs 1.19 rad). AUV mission flown from the sensor estimate (11-19, 0.20 m from the goal). Tethys and the ROV run on all four backends. Saved-map relocalization passes 2/2 in a textured tank (11-19). 11-20: long AUV routes (20 m, curved 23 m, 43 m two-leg) in a new open-water bay; geometry-only relocalization (2/2, structure in view) | implemented |
| I12 | [R10.6](#r106--six--and-eight-legged-robots) / [R10.7](#r107--segmented-and-additional-robot-forms) Multi-leg and forms | Done 2026-11-14: depth/IMU flipper policy, bounded gait slip/support recovery (unit-tested). 2026-11-19: a 40 Nm flipper variant with a full-press climb crosses the 0.18 m step (2/2). Saved-map Nav2 goals for hexapod, octopod and centipede (11-19, MuJoCo). 11-20: push-recovery mission (octopod recovers from 60–100 N pushes, 4/4); tracked vehicle climbs a five-step flight (3/3) with a ledge guard and goes up and over a flight (2/2); angled step climbs at 15–45°. 12-07: Isaac track law fixed for PhysX angular-rate jitter (stopped hull no longer rears: 0.66 rad as MuJoCo/Gazebo) and flipper joint rates; Isaac strong-flipper step 1/2, flight to step 2, up-and-over rolled over ([round](docs/status/evidence/r107-isaac-flipper-step-2026-12-07/README.md)); 12-08: a stopped-belt traction leak changed nothing (step 1/3) and was removed; in failed runs the rear flippers are back-driven past zero while their measured effort reads 2–7 Nm; a flat-ground bench found the Isaac flipper servo equal to MuJoCo's (same targets, same 0.690 rad floor contact, effort as its law predicts), so the low effort is specific to the loaded riser ([bench](docs/status/evidence/r107-flipper-servo-bench-2026-12-08/README.md)); a per-step log on the riser shows the drive holding the right target but delivering a median 6 Nm where its law asks 40, while the back-driven joints move at up to 2.9 rad/s against their 0.3 rad/s maximum (auto step 4/8 on Isaac with fixes 1 and 2); the importer had made the servo's 0.3 rad/s rating a hard PhysX joint bound, and with the flipper joints' bound raised to 20 rad/s the strong-flipper step is crossed 3/3 on Isaac (tilt 0.31–0.35 rad); the flipper joint-rate term then kicked the hull's yaw at each riser, and without it Isaac climbs the five-step flight (ledge x 2.58) and goes up and over (92.6 s, MuJoCo 92.8 s) as MuJoCo does. 12-08: Isaac gait physics at 250 Hz, multi-leg saved-map goals on Isaac 6/6. 12-26: each gait model has its own relief limit (hexapod ±7.5 mm, octopod and centipede ±30 mm) and `gait_rough_relief` adds 40 mm relief; the [terrain rounds](docs/status/evidence/r106-gait-terrain-2026-12-26/) include a follow-up [centipede round](docs/status/evidence/repeats-2026-12-29/README.md) with 1/4 pairs passing. At 0.02 mm stance precision [both Gazebo pairs passed](docs/status/evidence/repeats-2026-12-29/precision-dec31.json) and both PyBullet acquisitions stopped on foot support. Check the PyBullet centipede transition from seated feet into the first half-cycle. Per-model terrain missions remain | implemented |
| I13 | [R5.2](#r52--go2-quadruped-locomotion) / [R5.3](#r53--berkeley-humanoid-lite-balance-and-walking) / [R12](#r12--legged-policy-training) Legged | 2026-11-15: Go2W `wheeled_walk` policy strafes (MuJoCo 0.116, Isaac 0.271 m/s); BHL contract/export/warm start implemented, four runs not passed; 11-17: Go2 `get_up_roll` r2 (6000 iterations) stands 29/30 in training eval and gets up in a normal MuJoCo launch from side/back starts and 200–400 N knock-downs (60 N no longer topples it). Walk → get-up → walk switching measured. Go2 stairs not passed after 5 runs (r5 with a height scan steps at the riser; r6 training), G1 remains; 12-23: `go2_walk_r3` turns in place on all three simulators, Nav2 3/3 MuJoCo, 3/3 Gazebo, 1/3 Isaac, so himloco stayed the default ([round](docs/status/evidence/r52-go2-policy-2026-12-23/README.md)); later that day the open-source `go2_moe_cts` (MIT) climbed 18 cm stairs on three simulators ([round](docs/status/evidence/go2-stairs-backends-2026-12-23/README.md)), passed Nav2 9/9 and became the Go2's default ([round](docs/status/evidence/go2-moe-cts-walk-2026-12-23/README.md)). It got up after a fall in 15 of 18 MuJoCo runs; 12-24, with a retry, in 18 of 18 on MuJoCo, Isaac and Gazebo ([round](docs/status/evidence/go2-get-up-backends-2026-12-24/README.md)), and the G1 in 22 of 22 on MuJoCo and Isaac ([round](docs/status/evidence/g1-get-up-2026-12-24/README.md)). BHL holds turns for 60 s and walks for 40 s with a published fine-tune ([round](docs/status/evidence/r53-bhl-fork-policy-2026-12-23/README.md)). 12-27: physics and policy update can run on the GPU, about four times the samples per hour; A1 r3, Go2 r1 and G1 r1 GPU comparisons are recorded. G1 r1 fell on most slopes. B2 r3 passed 1/6 hills versus 4/6 deployed. Go2 r1 passed both Stop screens but only 2/16 hills versus 13/16 deployed. Retain the deployed policy ([evidence](docs/status/evidence/r12-slope-training-2026-12-26/README.md)) | partial |
| I14 | [R5.5](#r55--ackermann-rear-steer-and-anti-ackermann-cars) Cars | 2026-11-15: car course 13/13 on four backends (lookahead 1.25 × turning radius, forward escape when back-up is blocked); park-at-heading runtime and Drive-panel controls | implemented |
| I15 | [R3.6](#r36--external-robot-assets-in-normal-launch) Assets | 2026-12-24: Barkour v0/vB and ROBOTIS OP3 walk with policies trained in this lab, ToddlerBot 2XC with its project's policy, 12/12 screens without a fall ([round](docs/status/evidence/r36-last-walkers-2026-12-24/README.md)); 2026-12-23: Spot and ANYmal B/C walk with NVIDIA's Isaac Lab policies ([round](docs/status/evidence/r36-isaaclab-policies-2026-12-23/README.md)); Adam Lite and Fourier N1 walk with vendor policies, a soccer robot drives and two drones fly with lab controllers ([round](docs/status/evidence/r36-native-motion-2026-12-23/README.md)); Apollo, Berkeley Humanoid, Go1, G1 and Booster T1 walk with published MuJoCo Playground policies, 15/15 screens without a fall ([round](docs/status/evidence/r36-playground-policies-2026-12-23/README.md)); 2026-11-18: Kinova Jaco 2 gets lab servos (continuous joints with a declared source range; out-of-range zeros spawn at home); MuJoCo screen passes, PyBullet joint 4 overshot until the source-mass fix (P9, 12-23: 3/3) (display-only 65 → 64); 2026-11-18: KUKA iiwa and both Valkyrie forearms also get lab servos (display-only 69 → 66; R2 refused: placeholder hand limits); 2026-11-18: robot_assets ANYmal walks with a policy trained in a legged_gym template (MuJoCo 2/2 drive screens; display-only 66 → 65); 2026-11-17: UR10, UR5, YuMi controllable with declared lab servos (display-only 73 → 69); 2026-11-15: vendor policies for Booster T1 and Unitree G1/H1/H1_2, controllable siblings named, license/mesh audit (114/163 ok). 2026-12-27: Cassie and ToddlerBot 2XM walk on MuJoCo with published policies (3 of 3 flat-floor screens each). 2026-12-26 (implemented, screens queued): PR2 arms and R2 upper bodies get lab servos (display-only 64 → 59). EVE R3 and the PR2 get driven variants. Valkyrie moves its joints while hanging by the pelvis (59 → 58). Fixed-base Fetch passed on PyBullet and MuJoCo and Ginger on MuJoCo, PyBullet and Isaac, including GUI exercises. Isaac Fetch passed its fixed-base screen and GUI December 30. Mobile Fetch registered locally after passing drive, command loss and arm screens on Isaac, MuJoCo and PyBullet. Experimental localization, mapping and navigation use the Home footprint. [MuJoCo](docs/status/evidence/r36-local-arm-bench-2026-12-27/mobile-mujoco-20270102/README.md) passed localization and both SLAM screens. Recheck the second navigation goal with the lattice planner and a feasible heading. See R3.6. | partial |
| I16 | [R6.5](#r65--world-to-occupancy-generation) / [R6.6](#r66--external-world-library) / [R6.2](#r62--dynamic-and-sensor-disturbance-cases) Worlds | 2026-11-17: `<polyline>` geometry supported, polylines world installed (20/20 example scenes); upper floors covered by `--height` slicing. 2026-11-15: fixture review of 100 Gazebo examples, Fuel licences, 16 worlds with grids, actor collisions. Missions in new world classes are V9 | implemented |
| I17 | [R11](#r11--molar--probot-l-family) MOLAR | CELISCA route and transfer measured; transfer on all four backends. Unladen native and Open-RMF lift round trips pass. Loose cargo and Fleet GUI option implemented; 0.5 kg loaded boarding measured; 12-07: the loaded Open-RMF lift ride and return 3/3 (box retained in every sample, 3.0 m travel, drift at most 8.6 mm) and the unladen trip repeated 3/3; the cargo-loss response 3/3 (fault latched in 0.6–0.9 s, stopped in 1.0–1.2 s, 0.07 m travel); the RMF round trip with a parked Bumperbot peer in the fleet 2/2. 12-08: two robots taking the Open-RMF lift in turn 3/3 after a fleet landing gate and an RMF start-of-path skip; 12-09: mounted sensors from the manufacturer's technical description (front scan plane 12 cm, the fitted reverse scanner at 8 cm on `/scan_rear` in Gazebo over its unobstructed ±60°, both costmaps observing it); CELISCA mission 3/3 and the Bumperbot regression run pass ([round](docs/status/evidence/r11-molar-sensors-2026-12-09/README.md)); extrinsics from CAD and the manual, a physical survey remains | implemented |
| I18 | [P4](#p4--mujoco-large-world-speed) MuJoCo speed | [Private engine comparison](docs/status/evidence/p4-static-flex-2026-12-26/README.md) matched two 1,600-step Labbot replays. Both robots reported 1.000 RTF at rest on CELISCA floor 1 and hospital. Moving missions 3/4 with mesh reuse alone and 4/4 with implicitfast. Four same-integrator contact comparisons matched. [All four moving missions](docs/status/evidence/p4-static-flex-2026-12-26/README.md#december-29-moving-missions-above-real-time) passed at 1.049–1.050 RTF with the experimental engine and 1.05× pacing cap. | implemented |
| I19 | [R7](#r7--algorithm-breadth) Algorithms | 2026-11-14: Gazebo `sim_seed` (300/300 repeat), sensor-fault relay on all backends, 78 per-method ledger records (9 corrected, 8 noted mismatches) | implemented |
| I20 | [R9.1](#r91--provenance-licenses-and-clean-host-reproduction) Provenance | 2026-11-14: PX4 checkout + 25 submodules and all vendor sources scanned from their license files; 7 trees without license files listed for review | implemented |

Blocked: [R9.4](#r94--optional-physical-bumperbot-hil) physical hardware
(needs the robot and explicit authorization).

## 4. Validation queue (after implementation)

| Order | Tasks | What to measure |
|---|---|---|
| V1 | R13.1 | [December 29 review](docs/status/evidence/repeats-2026-12-29/README.md) Oomwoo stopped in all three furnished CELISCA repeats. Rear clearance alone still stalled. A two-sided wall failed the fixed push. SLAM bypassed the staged wall bases in both prior batches. Repeat with the repaired Gazebo launch and verify the loaded SDF. Vacuum repeats, more houses, the new carpet/mop/camera features. **2026-11-21:** rooms/spot/keep-out on MuJoCo, PyBullet and Isaac, 5/9 (Isaac 3/3, MuJoCo 2/3, PyBullet 0/3: docking ends 0.14–0.18 m off, a regression since 11-10) ([round](docs/status/evidence/v1-vacuum-backends-2026-11-21/README.md)); **2026-11-22:** docking fixed (settle gate, missed-entry retry): PyBullet 3/3, docked within 0.04 m; **2026-11-28:** the MuJoCo rooms freeze traced by contact dump to the oomwoo description (casters level with the wheels carried ~96 N while the wheels had 0-9 N; the full-friction rim wedged against the window wall and lifted a wheel); casters raised 2 mm and shell mu 0.2, then 15/15 on Gazebo, MuJoCo (twice), PyBullet and Isaac, docked within 0.064 m ([round](docs/status/evidence/v1-vacuum-caster-shell-2026-11-28/README.md)) |
| V2 | R5.1, R6.1 | Bumperbot/Labbot repeats over seeds, actor maps, SLAM/3D modes. **2026-11-21:** mission repeat on four backends × nav_obstacle/nav_maze, 16/16 passed ([round](docs/status/evidence/v2-nav-matrix-2026-11-21/README.md)). **2026-11-28:** three more maps, 10/12: nav_warehouse 4/4, small_house 3/4, simple_office 3/4 after fixing PyBullet/Isaac world planes (a 1 cm slab clamped the caster) and regenerating its placeholder grid with a two-slice union; Gazebo AMCL drift in the wall-less office and Gazebo small_house reliability (1/3, two failure modes) remain ([round](docs/status/evidence/v2-more-maps-2026-11-28/README.md)); **2026-12-01:** Gazebo small_house 3/3 (cell now 4/6); the Gazebo simple_office drift came from its 0.5 m spawn drop (Bumperbot landed 16 mm into the floor and spun its wheels for 6 s, so odometry started 40–45° wrong); with a 0.1 m spawn it passes 2/3 (was 0/5), one goal still drifting 0.55 m in the open room ([round](docs/status/evidence/v2-gazebo-health-2026-12-01/README.md)); simple_office's new spawn 3/3 on the other backends, and warehouse_demo and bigger_warehouse (placeholder grids replaced by generated, reviewed ones; spawns 0.1 m) 8/8 on four backends; the generator now makes even-sized grids residential_demo (new grid, ground spawn moved off the table) 4/4 ([round](docs/status/evidence/v2-spawn-height-2026-12-01/README.md)); **2026-12-06 actor map:** scripted people now move as bodies on MuJoCo, PyBullet and Isaac (`robot_lab_utils/actor_motion.py`, matching Gazebo's spline to 4 µm), and `nav_dynamic` has three walkers (its old moving boxes never moved in Fortress); every backend's lidar saw them in 97–100 % of in-view scans after an Isaac lidar fix; goals across two walkers' paths 12/12 on four backends (closest 0.41 m centre to centre, no contact), seeded goals 12/13 (one Isaac near-wall heading abort, one Isaac start without localization; the heading abort was Humble RPP turning to the goal point just outside the 0.07 m tolerance while the controller server reset the stateful goal checker on each 1 Hz replan, fixed by `robot_lab_controller::GoalLatchingRPP`, the default for RPP (`rpp_goal_latch:=false` restores Nav2's): Bumperbot 7/7 on four backends with every goal latched once and no progress failure, against 1–5 progress failures in three earlier variants, Labbot and A1 pass [round](docs/status/evidence/v2-goal-latch-2026-12-06/README.md)); a walker shoves a parked robot with `actor_collisions:=true` on all four backends (0.46 m Gazebo, 1.2–1.5 m on the kinematic stand-ins) and passes through it without [round](docs/status/evidence/v2-actor-maps-2026-12-06/README.md); **2026-12-06 Isaac start stall:** twice in 387 Isaac launches the runtime reported ready and never stepped, and the mission waited 600 s silently; the spawner now reports it on `/robot_lab/health` and in its log after 30 s, and its runtime commands go through a writer thread so a runtime that stops reading can no longer block the executor (a SIGSTOP freeze was reported only on resume before, at 31 s after); the cause of the hang is open ([check](docs/status/evidence/v2-isaac-stall-2026-12-06/README.md)); **2026-12-07 SLAM/3D:** slam_toolbox mapped `nav_obstacle` and `nav_maze` on all four backends (8/8 routes, trajectory RMSE 0.013–0.061 m, precision 0.93–1.00) and RTAB-Map 3D SLAM `nav_obstacle` on MuJoCo and Gazebo (0.032–0.035 m, precision 1.00) ([round](docs/status/evidence/v2-slam-2026-12-07/README.md)); **2026-12-07 seeds:** the mission matrix with seeds 2 and 3 for Bumperbot and Labbot on four backends × two maps 32/32, so every cell has passed three seeds; indexed (820 records), matrix 354 cells ([round](docs/status/evidence/v2-nav-seeds-2026-12-07/README.md)) |
| V3 | R5.5, R5.6, P5, P6 | Car course and 4WS/mecanum patterns on all backends and maps. **2026-11-21:** `nav_obstacle` 11/12 for the three cars ([round](docs/status/evidence/v3-car-matrix-2026-11-21/README.md)) and 20/20 for four 4WS patterns and mecanum ([round](docs/status/evidence/v3-4ws-matrix-2026-11-21/README.md)). **2026-11-28:** the failed Isaac Ackermann cell passed with the updated goal B heading, ending 0.060 m from the goal ([rerun](docs/status/evidence/v4-tight-goal-heading-2026-11-28/README.md)). **2026-12-07:** the three cars on four backends, `nav_obstacle` seeds 2 and 3 and `nav_warehouse` seed 1, 35/36; the MuJoCo rear-steer warehouse goal B sits behind a 0.6 m gap that the goal selector passes only by float rounding (0/3 with repeats) ([round](docs/status/evidence/v3-car-seeds-2026-12-07/README.md)). **2026-12-08:** the four 4WS patterns and the mecanum car on `nav_warehouse` (seed 1) and `nav_obstacle` (seed 2) on all four backends, 40/40, largest error 0.228 m; indexed (914 records), matrix 386 measured cells ([round](docs/status/evidence/v3-4ws-maps-2026-12-08/README.md)) |
| V4 | R5.2, R5.3, R12, P7 | [December 29 review](docs/status/evidence/repeats-2026-12-29/README.md) Hill Navigation passed 15/30 with clearing vs 8/30 without. Multi-leg mapping and Navigation completed 18/23 pairs. Legged walking, turning, navigation and terrain, per backend. **2026-11-22:** the October nav_obstacle mission repeated, 13/24 cells: A1 6/6 as before, Go2 2/3 on each backend (Oct 3/3, 2/3, 3/3), G1 0/3 MuJoCo and 1/3 Isaac (Oct 3/3, 2/3), then 6/6 after restoring the G1 policy gains that 1c665db4 had changed, B2 0/3 at the default goal radius and 2/3 at the inferred October radius ([round](docs/status/evidence/v4-legged-nav-2026-11-22/README.md)); **2026-12-03:** the forward-arc recovery tree now backs away 0.3 m (Nav2 BackUp, else a forward step) before replanning; the Gazebo Go2 seed-1 lethal-start abort came from a tree with no backward move; Go2 12/12 on Gazebo, MuJoCo and Isaac (was 6/9); B2 MuJoCo reaches goal B 3/3 but still ends outside 0.30 m (0/3); a custom escape plugin for starts in collision was built, found unnecessary (Nav2 clears the footprint in the local costmap) and removed ([round](docs/status/evidence/v4-escape-recovery-2026-12-03/README.md)); B2 with a 0.15 m goal tolerance (was 0.25) then passed 3/3 on MuJoCo (was 0/3) ([round](docs/status/evidence/v4-b2-goal-tolerance-2026-12-03/README.md)); walking on generated terrain measured 2026-12-07, 23/24 lines (V9 [round](docs/status/evidence/v9-terrain-walk-2026-12-07/README.md)); **2026-12-07:** walking/turning screens: only G1 passed at first; a new yaw-rate trim in the legged policy controller fixes A1's small-command turn floor (0.10-0.33 → 0.98) and every arc heading, B2 passes on Isaac at 0.5 m/s, Go2 still cannot turn on the spot (policy limit); the legged Nav2 mission with the trim 18/18 ([round](docs/status/evidence/v4-legged-motion-2026-12-07/README.md)); **2026-12-18:** terrain navigation, implemented and experimental. `terrain_localization` matches the scan's ground hits to the known terrain surface and owns map -> odom (AMCL reports only), the ground returns are filtered before the costmaps, and leg odometry judges stance from the plane of the feet. On `generated_hills_legged` (the same terrain, slopes blocked above 25 deg) the Nav2 mission passed 13/24 - Go2 7/9 (Gazebo 3/3), A1 5/6, G1 1/6 (two falls), B2 0/3 - and flat nav_obstacle 4/4; on the 15 deg map the Go2 footprint still gets trapped by blocked cells ([round](docs/status/evidence/v4-terrain-nav-2026-12-18/README.md)). **2026-12-25:** every generated terrain's navigation map was mirrored north-south until today, so the December 18 counts describe a wrong map; maps regenerated and missions repeated. With forward curves planned for the whole body, nearby goal poses and foot-height corrections: Go2 15/18 on the 25 deg map (6/18 with the earlier planner) and 5/6 on the 15 deg map. A check of the returned path (Nav2 shifted its last curve by up to 0.1 m) then took eight tight goal pairs from 11/16 to 28/32. The A1 and G1 stall on steep slopes; on the 15 deg map A1 5/9, G1 5/6; B2 7/9 on MuJoCo; flat nav_obstacle 8/8 ([round](docs/status/evidence/v4-terrain-nav-moe-2026-12-25/README.md)). The B2 on Isaac passes 2/6 on the 25 deg map and 2/3 on flat ground: its policy can slide back after a stop on a slope. A B2 policy that stands on slopes and two tight goal pairs for the Go2 on MuJoCo remain. **2026-12-27:** in six of eight recent aborted hill goals the robot already stood on a blocked map cell, so the controller and every recovery move refused to start. [60 paired missions](docs/status/evidence/repeats-2026-12-29/hill-table.md) met the [adoption criteria](docs/status/evidence/v4-footprint-clearing-2026-12-27/README.md). Generated terrain navigation now frees cells under the footprint before applying scan obstacles. Use `terrain_footprint_clearing:=false` for the previous behavior. |
| V5 | R5.4, R5.10, R5.11, P8 | PX4 flight in every installed world; mapped-obstacle flight. **2026-11-22:** manual GUI flight screen in 7 of 8 sampled worlds ([round](docs/status/evidence/v5-px4-worlds-2026-11-21/README.md)); moving-walker flight 3/3 ([round](docs/status/evidence/v5-drone-moving-2026-11-22/README.md)). **2026-11-27:** the eighth sampled world, Terrain Heightfield, passed takeoff, manual controls, command loss and landing on the elevated X500 pad ([receipt](docs/status/evidence/v5-px4-worlds-2026-11-21/terrain-heightfield-gui-2026-11-27.json)). **2026-11-28:** 11 of 12 more installed worlds pass, two after X500 flight spawns; small_warehouse then passed too once its X500 spawn stands on the raised GroundB floor (gear was 34 mm under the collision face) ([round](docs/status/evidence/v5-px4-more-worlds-2026-11-28/README.md)). **2026-12-01:** a generic spawn-height probe (`scripts/probe_flight_spawns.py`) ray-casts the static collision scene under the X500 feet in every world: all 33 registry aerial worlds pass, and it reproduces the old small_warehouse fault ([probe](docs/status/evidence/v5-flight-spawn-probe-2026-12-01/README.md)). Marine/workcell maps are not offered to aerial robots by the registry. **2026-12-07:** flight over generated terrain on Gazebo and MuJoCo, 15/16 with routes over a ridge (V9 [round](docs/status/evidence/v9-terrain-flight-2026-12-07/README.md)); PX4 flies the Iris on PyBullet too (`px4_pybullet_plant.py`): `aerial_course` 3/3, `generated_hills` 4/4 and ridge routes 4/4 after the plant's friction was raised to the other backends' 1 (Bullet multiplies coefficients; an Iris slid 1.5 m and rolled over on a 12° slope) ([round](docs/status/evidence/v5-pybullet-flight-2026-12-07/README.md)); **2026-12-08:** PX4 flies the Iris on Isaac Sim too (`px4_isaac_plant.py` with a Kit-side physics server): `aerial_course` 3/3, `generated_hills` 4/4, ridge routes 4/4, every landing upright ([round](docs/status/evidence/v5-isaac-flight-2026-12-08/README.md)); people who react to the drone (new `aerial_moving_reactive`: walker 0 stops and walker 1 turns back within 3 m) in the moving-walker flight 3/3, reactions in every run, walkers no closer than 1.73 m ([round](docs/status/evidence/v5-reacting-people-2026-12-08/README.md)); **2026-12-08:** a car (4 m/s) and a group of five people crossing the route in the new `aerial_moving_traffic` 3/3 in the final configuration (people no closer than 1.72 m, the car 1.95 m), after adding vehicle tracks that ignore cluster ends clipped by the camera's view and walkway lines along each track's observed travel; a first round came within 0.25 m of a person who turned back out of view, and the 30 m field's edge starved the high camera of depth ([round](docs/status/evidence/v5-traffic-2026-12-08/README.md)); vehicle tracking stays weak (a moving car track in 2-14 of about 170 samples, limited by the 8 m depth range and the view's width) |
| V6 | R5.7, R5.8, R5.9 | Arm, hand and mobile-manipulation missions per backend. **2026-11-22:** Panda cube GUI 4/4, Panda can on MuJoCo/PyBullet/Gazebo 3/3, Shadow hand 2/2, TIAGo RGB-D arm retreat 2/2 (later failed withdrawal, see I6) after fixing an IK regression from 11-20 found by bisect ([round](docs/status/evidence/v6-manipulation-2026-11-22/README.md)); **2026-12-10:** the Allegro hand's grasp cycle on PyBullet 3/3 and Isaac 3/3 (first hand off MuJoCo, [round](docs/status/evidence/r58-allegro-urdf-2026-12-10/README.md)); **2026-12-17:** the LEAP hand's cycle on PyBullet 3/3 and Isaac 2/3 ([round](docs/status/evidence/r58-leap-urdf-2026-12-17/README.md)); **2026-12-20:** the LEAP on Isaac 3/3 with its own grasp, designed with Isaac in the loop, and PyBullet 3/3 again ([round](docs/status/evidence/r58-isaac-self-collision-2026-12-20/README.md)); **2026-12-21:** the Shadow Hand's URDF bench cycle on PyBullet 3/3 and Isaac 0/3; the block never rose on Isaac ([round](docs/status/evidence/r58-shadow-urdf-2026-12-21/README.md)); later that day Isaac 3/3 with a declared joint armature and its own grasp, PyBullet 3/3 ([round](docs/status/evidence/r58-shadow-isaac-hold-2026-12-21/README.md)); the Allegro carried 0.3 m by the Franka FER arm, PyBullet 3/3 and Isaac 0/1 ([round](docs/status/evidence/r58-arm-transport-2026-12-21/README.md)); **2026-12-23:** the LEAP on the FER (PyBullet 3/3, Isaac 6/6, [round](docs/status/evidence/r58-leap-arm-transport-2026-12-23/README.md)) and the Shadow on a UR10e (PyBullet 3/3, Isaac 7/7, [round](docs/status/evidence/r58-shadow-arm-transport-2026-12-23/README.md)) carried 0.3 m, with a runner that waits for the arm to stand still; one Isaac Shadow cycle on the earlier runner failed; the PyBullet LEAP and Allegro repeated at their source mass 3/3 ([round](docs/status/evidence/r58-hand-source-mass-2026-12-23/README.md)); the Robotiq 2F-85 bench cycle PyBullet 3/3 and Isaac 3/3 after 2/3 with a soft linkage ([round](docs/status/evidence/r58-robotiq-urdf-2026-12-23/README.md)), and carried by the FER PyBullet 3/3 and Isaac 3/3 ([round](docs/status/evidence/r58-robotiq-arm-transport-2026-12-23/README.md)); the UMI gripper's bench cycle ([round](docs/status/evidence/r58-umi-urdf-2026-12-23/README.md)) and FER transport ([round](docs/status/evidence/r58-umi-arm-transport-2026-12-23/README.md)), PyBullet 3/3 and Isaac 3/3 each; the DEX-EE's bench cycle ([round](docs/status/evidence/r58-dexee-urdf-2026-12-23/README.md)) and UR10e transport ([round](docs/status/evidence/r58-dexee-arm-transport-2026-12-23/README.md)), PyBullet 3/3 and Isaac 3/3 each; **2026-12-09:** the Isaac TIAGo caster friction swept: every value that stops the parked creep also stops or halves driving, so the source 0.01 stays ([sweep](docs/status/evidence/v6-tiago-caster-2026-12-09/README.md)); Isaac fetch, other hands and the F100 live fetch (R14.3) remain |
| V7 | R10.1–R10.8 | Fleet, swarm, marine, multi-leg and form missions, loss and reset. **2026-11-22:** multi-leg saved-map goals (MuJoCo nav_obstacle, PyBullet nav_empty) 6/6 and tracked Nav2 route and command loss on MuJoCo/PyBullet 8/8 ([round](docs/status/evidence/v7-mobile-families-2026-11-22/README.md)); the USV marine round on four backends 8/8 ([round](docs/status/evidence/v7-marine-usv-2026-11-22/README.md)); swarm aggregation 3/3 gathered (together 33–71 %) ([round](docs/status/evidence/v7-swarm-aggregation-2026-11-22/README.md)); fleet_ward doors/docking/energy 3/3 ([round](docs/status/evidence/v7-fleet-ward-2026-11-22/README.md)); fleet lift/RMF, Tethys AUV on four backends 8/8 (cruise/turn as on 11-19) ([round](docs/status/evidence/v7-marine-auv-2026-11-22/README.md)); lab ROV on four backends 8/8 ([round](docs/status/evidence/v7-marine-rov-2026-11-22/README.md)); fleet lift transport MOLAR 2/2 and Bumperbot 1/1 ([round](docs/status/evidence/v7-fleet-transport-2026-11-22/README.md)); swarm attraction 2/2 ([round](docs/status/evidence/v7-swarm-attraction-2026-11-22/README.md)); 11-28: a flocking peer search keeps the group together (within sensing range 92–100 %, was 24 %), and a migration term applied only while peers are seen moves it 6.2–6.4 m in 120 s at 85–100 % ([round](docs/status/evidence/v7-swarm-flocking-2026-11-28/README.md)); **2026-12-01:** coordinator fleet resets of a running mission 11/11 by truth for two, four, six and eight members (back within 3 cm and settled, world clock continuous, result invalidated); finished runs now refuse resets after a late reset overwrote a success; eight members needed longer spawner switch, readiness and fleet startup deadlines, and one of two eight-member missions stopped itself on stale peer feedback under load ([round](docs/status/evidence/v7-fleet-reset-during-mission-2026-12-01/README.md)); **2026-12-06:** snake saved-map goals: AMCL now starts at the current pose (a 0.03–0.10 m arming creep had left goals 0.10–0.21 m short), the wave no longer jumps on reverse commands and the goal checker fits the contract; MuJoCo 1/3, every pass within 0.11 m, near-goal positioning open ([round](docs/status/evidence/v7-snake-localization-2026-12-06/README.md)); **2026-12-07:** the Open-RMF lift round trip (MOLAR, L0 → L1 → L0 through RMF patrols) repeated 3/3, arrivals within 0.075 m, settled, on the right floor map ([round](docs/status/evidence/v7-rmf-lift-2026-12-07/README.md)); the snake saved-map goal 2/3 with a 0.025 m/s approach floor ([round](docs/status/evidence/v7-snake-approach-2026-12-07/README.md)); Isaac tracks with the contact-force law ([receipt](docs/status/evidence/r107-isaac-tracks-2026-12-07/README.md)); the payload lift ride (MOLAR loaded, 2026-12-07), the mixed-fleet lift turns (MOLAR and a Bumperbot, 2026-12-08, below) and amphibious on Isaac (2026-12-08: shore round trip 3/3, [round](docs/status/evidence/r107-amphibious-isaac-2026-12-08/README.md)) are done; the snake's saved-map goal 3/3 on MuJoCo after a scan-registration fix (2026-12-08, [round](docs/status/evidence/v7-snake-radius-2026-12-08/README.md)); the snake's PyBullet saved-map goal 2/2 (2026-12-08, near the 0.15 m limit: its passive wheels still skid); **2026-12-07:** two robots taking the Open-RMF lift in turn (MOLAR and a Bumperbot) 0/3: lift exclusivity held, but every run deadlocked because the waiting passenger parks in the single landing lane the other must leave by; **2026-12-08:** a landing gate in the fleet controller (no member enters a landing zone while another holds the car or a landing) and an RMF adapter skip of leading path waypoints the robot already stands on, then 3/3 (582–590 s, never both in the car, 2.35 m apart at closest; MOLAR's solo lift trip still passes) ([round](docs/status/evidence/v7-lift-turns-2026-12-07/README.md)); **2026-12-08:** multi-leg saved-map goals on Isaac 6/6 at 250 Hz physics (none had passed there) and the Gazebo hexapod 2/3 after an initial-pose fix ([round](docs/status/evidence/r106-gait-isaac-rate-2026-12-08/README.md)) |
| V8 | R11 | MOLAR repeats and identified dynamics. **2026-11-22:** station transfer on Gazebo, MuJoCo, PyBullet and Isaac and the CELISCA floor transfer 10/10; CELISCA Nav2 mission 2/3 (goal B aborted once in lethal start, open) ([round](docs/status/evidence/v8-molar-repeats-2026-11-22/README.md)); **2026-12-06:** the goal-B abort reproduced and fixed: MOLAR stopped beside a pillar corner with its estimate 0.09 m inside the 0.31 m inscribed radius, and the refused Spin, first step of a strict recovery sequence, ended the goal; the spin trees now go on to wait, back up or drive forward; the reproduction 1/1 aborted before, 3/3 after (0.06–0.16 m), the CELISCA mission 3/3 and Bumperbot nav_obstacle 2/2 on Gazebo/MuJoCo, and a later CELISCA run recovered from the same lethal start naturally ([round](docs/status/evidence/v8-lethal-start-2026-12-06/README.md)); **2026-12-09:** with the manual's scanner layout (reverse scanner on `/scan_rear`) the CELISCA mission 3/3 (truth 0.05–0.23 m; mean 0.150 m against 0.085 m on 12-06, mostly AMCL error, not attributable over three runs); the simulated limits (0.25 m/s, 0.3 m/s², on-the-spot turns) sit inside the published specification (1.2 m/s, reverse 0.3 m/s; no acceleration published) ([round](docs/status/evidence/r11-molar-sensors-2026-12-09/README.md)); identified dynamics need real-robot data |
| V9 | R6.2–R6.7 | World geometry, actors, disturbances, terrain contact on all backends. **2026-11-22:** Bumperbot MuJoCo Nav2 mission under seeded scan noise/dropout and a 30 s half-scan occlusion 9/9, and a 0.3 m bias and 15 s blackout 6/6: no goal lost, blackout cost up to 36 s and 0.28 m ([round](docs/status/evidence/v9-sensor-faults-2026-11-22/README.md)); **2026-11-28:** harder scan faults force recoveries: a 1 s scan delay 3/3 with recoveries costing 8-9 s, near outliers 2/3, phantom-near (ranges 0.6 m short) 0/3 with goals aborting during the fault ([round](docs/status/evidence/v9-harder-faults-2026-11-28/README.md)); **2026-12-01:** odometry/IMU faults with the EKF on measured wheel odometry: a 0.1 rad/s gyro bias 1/3 (one heading never settled; one 86° yaw loss after which Nav2 reported goal B reached 7.05 m off in truth), a 0.1 m/s wheel-velocity bias 3/3 at +26–52 s, 90 % wheel dropout 3/3; the relay now publishes reliable (best-effort output had starved the EKF's IMU input) ([round](docs/status/evidence/v9-odom-imu-faults-2026-12-01/README.md)); opt-in AMCL random-particle recovery (`amcl_recovery:=true`) did not help: gyro bias 0/3, one seed relocalized 2.9 m wrong ([round](docs/status/evidence/v9-amcl-recovery-2026-12-01/README.md)); **2026-12-01 PyBullet:** both strata repeated: clean 3/3, phantom-near 0/3, scan-delay 3/3, near-outliers 3/3, gyro-bias 1/3, wheel-bias 2/3, wheel-dropout 3/3; three more goals reported reached where truth disagreed (0.84/0.63 m, 89° heading) ([round](docs/status/evidence/v9-pybullet-faults-2026-12-01/README.md)); **2026-12-01 health monitor:** opt-in `localization_health:=true` scores scan-to-map agreement at the estimate (calibrated on the R7.3 bags, threshold 0.6); live on PyBullet it flagged all 3 truth-failed reported successes and no clean goal ([round](docs/status/evidence/v9-localization-health-2026-12-01/README.md)); **2026-12-01 Gazebo/Isaac:** scan strata on all four backends now (Gazebo clean/delay/outliers 3/3, phantom-near 0/3; Isaac clean/delay 3/3, outliers 1/3 from RPP collision stops with good localization, phantom-near 0/3); the monitor flagged both Gazebo truth-failed successes and no passing goal ([round](docs/status/evidence/v9-gazebo-isaac-faults-2026-12-01/README.md)); gyro bias then on Gazebo 0/3 and Isaac 1/3, so it defeats all four backends; the monitor caught 4 of 6 truth-failed successes there (9 of 11 in walled worlds overall, 2 false alarms); the GUI Live Monitor now shows the health verdict; **2026-12-03:** Gazebo takes wheel-odometry faults (the diff-drive controller is remapped inside its ros2_control plugin): wheel-bias 3/3 at +30–42 s on resume A, wheel-dropout 3/3 ([round](docs/status/evidence/v9-gazebo-wheel-faults-2026-12-03/README.md)); **2026-12-03 relocalization:** opt-in `localization_relocalize:=true` acts on the flag: after 1 s degraded it searches 1 m and every heading for a clearly better scan fit and sends it to AMCL, gated by travel since the last healthy score; never moved a truth pose in 791 recorded scans and recovered 0.6–1 m/20–90° errors without a wrong pick; live gyro-bias 6/6 on PyBullet and MuJoCo (was 2/6), clean 6/6 with no attempt, phantom-near 2/6 (was 0/6), no correction worsened the estimate in truth; the first ungated version moved a good estimate 0.73 m under the phantom scan ([round](docs/status/evidence/v9-relocalization-2026-12-03/README.md)); relocalization then on Gazebo (gyro-bias 2/3, was 0/3) and Isaac (2/3, was 1/3) with clean 6/6 untouched, 10/12 over four backends against 3/12 without; it fixed a health-node bug where an EKF transform trailing each scan by 33–50 ms left Isaac scans unjudged; the Isaac wheel strata passed 6/6, so wheel faults have run on all four backends ([round](docs/status/evidence/v9-relocalization-gazebo-isaac-2026-12-03/README.md)); the search now starts below a 0.8 score (verdict stays 0.6): gyro-bias 11/12 over four backends, clean 12/12 with no accepted correction, phantom-near 3/6 ([round](docs/status/evidence/v9-relocalize-trigger-2026-12-03/README.md)); **2026-12-03 recovery times** from 133 recorded fault runs: back within 0.15 m and 5° for 2 s after the fault in a median 0.1 s after scan occlusion, bias, delay or outliers, 10.7 s after a 15 s scan blackout, 6 s after a wheel bias; gyro bias 8/15 recovered (median 31 s) with AMCL alone against 12/12 (median 0.4 s) with relocalization; phantom-near 9/15 (median 21 s) against 5/6 (1.7 s) ([stats](docs/status/evidence/v9-recovery-stats-2026-12-03/README.md)); **2026-12-06 actors on every backend:** walking people seen by all four lidars and avoided by Bumperbot 12/12 (V2 [round](docs/status/evidence/v2-actor-maps-2026-12-06/README.md)); a walker shoves a parked robot on all four backends (push 0.46–1.53 m, not yet consistent); **2026-12-06 relocalization on two more maps:** gyro bias on `nav_maze` and `small_house` (MuJoCo, PyBullet, seeds 1–3) 11/12 with relocalization against 3/12 without, clean 12/12 with no attempt, no wrong-place correction in the maze; the failure was a correction AMCL applied 1.2 s late during a recovery spin (29° of turning lost, 43° off), so corrections are now carried along odometry to its newest transform and none is tried above 0.4 rad/s: 12/12, clean 4/4 ([round](docs/status/evidence/v9-relocalize-maps-2026-12-06/README.md)); **2026-12-07 driving on generated terrain:** straight 8 m lines across `generated_hills` (four headings, grades to 35°) reached 16/16 for the Ackermann car on Gazebo, MuJoCo, PyBullet and Isaac (0.27–0.30 m/s, pitch against grade 0.9–3.2° RMS, wheel slip at most 3 %) and 11/12 for `lab_tracked` (Isaac added later the same day with the contact-force track law: 4/4, [receipt](docs/status/evidence/r107-isaac-tracks-2026-12-07/README.md)); the diamond-stance indoor robots stall where the terrain unloads their drive wheels onto their casters, Bumperbot 4/16 and Labbot 6/16 with stall points differing by backend (Isaac first, PyBullet last) ([round](docs/status/evidence/v9-terrain-drive-2026-12-07/README.md)); **2026-12-07 walking on generated terrain:** the same lines for the A1, Go2 and G1 policies reached 23/24 on their backends (A1 MuJoCo/Isaac 8/8, Go2 MuJoCo/Isaac/Gazebo 12/12, G1 3/4 on Isaac after a fall on the 35° line), at flat-ground trunk height and speed; the first round reached 9/24 because every backend cleared the spawn above z=0 only and the feet started inside the 0.95 m pad, so the map profile now records `spawn.ground_z` and the launch clears above it (`spawn_ground_z`) ([round](docs/status/evidence/v9-terrain-walk-2026-12-07/README.md)); **2026-12-07 flight over generated terrain:** PX4 Flight mode from the spawn pad with the takeoff check, a planned route and a landing on the hillside: `generated_hills` 8/8 on Gazebo (X500) and MuJoCo (Iris), landing on 5–16° slopes within 2.3° of the grade; over a ridge of the new `generated_flight_ridges` (6 m relief) 7/8 after the aerial planner measured heightmaps on their own grid (one route took 550 s against its 25 s budget, now 11–19 s); the MuJoCo Iris rolled over after touching down on an 18° slope; the drone now spawns on the terrain's pad ([round](docs/status/evidence/v9-terrain-flight-2026-12-07/README.md)); **2026-12-08:** the walker shove repeated twice more per backend: every backend repeats itself to the millimetre (Gazebo 0.461, MuJoCo 1.231, PyBullet 1.532, Isaac 1.300 m), so the 3.3× spread is each engine's person model and friction pair; not tuned, as there is no physical reference to match ([round](docs/status/evidence/v9-actor-push-repeats-2026-12-08/README.md)) |
| V10 | R7.1–R7.8 | Fair five-method comparisons per category. **2026-11-22:** global (Dijkstra, A*, PRM, RRT, RRT*) and local (Nav2 RPP, DWB, MPPI; robot_lab RPP, Follow-the-Gap) planners on the R7.6/R7.7 Gazebo maze protocol at one revision, 145/150 goals; MPPI 15/15 only with its Arrival fallback ([round](docs/status/evidence/v10-planner-comparisons-2026-11-22/README.md)); the offline R7.2–R7.5/R7.8 benchmarks reproduce October's accuracy exactly ([round](docs/status/evidence/v10-offline-benchmarks-2026-11-22/README.md)); Gazebo control round 6 × 15/15 as in October, cross-track 3–14 % higher ([round](docs/status/evidence/v10-control-comparison-2026-11-22/README.md)); **2026-11-28:** NavFn 15/15, Voronoi 15/15, State Lattice 10/15 and Hybrid-A* 8/15, with A* 15/15 and Dijkstra 14/15 re-run at the same revision; Hybrid-A* circled because a diff-drive base got the car DUBIN 0.4 m search, and 15/15 after diff bases get a 0.15 m radius; Lattice replans fail near the goal ([round](docs/status/evidence/v10-more-planners-2026-11-28/README.md)); **2026-12-01:** State Lattice 14/15 with a near-goal Smac 2D fallback (five failed lattice replans finished by the 2D planner; the one abort was an RPP collision stop) ([round](docs/status/evidence/v10-lattice-fallback-2026-12-01/README.md)); the R7.3 live scan replays (Gazebo and MuJoCo bags; plain, biased odometry, wrong-pose recovery) repeated with every accuracy value identical to October ([round](docs/status/evidence/v10-live-replays-2026-12-01/README.md)); the Gazebo control cross-track rise split by source: +0.44 cm mean over 30 paired trials (t 3.3), not in plans, sensor rates or average AMCL error; MPC/NMPC command rates fell ~1 Hz ([analysis](docs/status/evidence/v10-control-crosstrack-2026-12-01/README.md)); **2026-12-06:** MPPI alone (no Arrival fallback) re-run on the R7.7 protocol, 10/15 (October 7/15); every failure parked 0.07–0.18 m out by estimate with zero commands, so the goal checker is not what fails and a goal-latching wrapper (`robot_lab_controller::GoalLatching`, `mppi_goal_latch:=true`, opt-in) did not help (8/15); the Arrival fallback stays the remedy ([round](docs/status/evidence/v10-mppi-latch-2026-12-06/README.md)); **2026-12-09:** a bisect of the cross-track rise in a separate test clone (nine steps × 30 paired trials) was inconclusive: it named `d6638c11`, a fleet-only commit the run never loads, whose step is 0.17 ± 0.15 cm; the good end itself re-measured +0.125 cm, so part of the rise is the host, and the rest (about 0.3 cm, steps before November 2 at +0.12 cm, later at +0.35 cm) is below what 30 trials per step resolve ([bisect](docs/status/evidence/v10-bisect-2026-12-09/README.md)) |
| V11 | R8.1, R8.3 | Backend mission matrix; concurrent experiments with budgets. **2026-11-21:** support matrix regenerated, 342 measured cells ([matrix](docs/status/evidence/support-matrix-2026-11-21/README.md)); **2026-11-22:** the October concurrency protocol repeated (serial, paired, budget stop) and Gazebo + MuJoCo + PyBullet Nav2 jobs at once 6/6, after fixing `enable_joystick:=false` removing Gazebo's velocity mux ([round](docs/status/evidence/v11-concurrency-2026-11-22/README.md)); **2026-11-28:** Isaac alone and Isaac + MuJoCo 5/5 with a 1200 % Isaac CPU budget (800 % stopped it) ([round](docs/status/evidence/v11-isaac-concurrency-2026-11-28/README.md)); **2026-12-01:** coordinator reset 20 s into a Nav2 workload 6/6 on MuJoCo ×2, PyBullet ×2, Gazebo and Isaac: acknowledged, robot back at spawn by truth (≤ 0.6 mm), result invalidated, cleanup complete; the job ends about 2 s after the reset ([round](docs/status/evidence/v11-reset-during-workload-2026-12-01/README.md)); the coordinator now applies the job seed to Gazebo (`sim_seed`), refuses a conflicting one and records why MuJoCo/PyBullet/Isaac take none; two seeded Gazebo jobs passed with "simulation seed 42" logged ([round](docs/status/evidence/v11-simulator-seed-2026-12-01/README.md)); **2026-12-26:** support matrix regenerated, 524 cells, of which 491 passed every run of their newest round ([matrix](docs/status/evidence/support-matrix-2026-12-26/README.md)) |
| V12 | P2 | Physical joystick trial. **2026-12-10:** trial kit ready: a recorder that times each operator event (enable, neutral, unplug, Space, close) to the mux output reaching zero and the base stopping by truth, an eight-step checklist, and a dry run without a gamepad (GUI `/key_vel` stand-in on MuJoCo: stopped 0.33 s after the unplug event); the physical trial waits for a gamepad (this host has only its touch panel as `js0` and no `uinput`); **2026-12-17 correction:** the ROS `joy_node` path opens SDL index 0, not `js0`, and SDL excludes the touch panel, so a gamepad plugged in also reaches the deadman (button 5) path; GUI Space does not override a held deadman (mux priority 99 over 90), recorded as checklist step 8 ([kit](docs/status/evidence/v12-joystick-trial/README.md)) |
| V13 | R9.1–R9.3 | [December 29 review](docs/status/evidence/repeats-2026-12-29/README.md) Bumperbot simple_office passed 13/13 on the four simulators. **2026-12-09:** reproduction at `41cd4d97` passed in a fresh ROS 2 Humble container: 25 packages built, 1535 fast tests passed, Bumperbot missions passed on MuJoCo, Gazebo and Isaac, and all 25 golden-comparison figures matched the host ([round](docs/status/evidence/r91-clean-host-2026-12-09/README.md)). Seven [measured comparison guides](docs/tutorials/README.md#measured-comparisons) link the original and repeated experiments. **2026-12-19 (implemented, experimental):** the GUI queue and `robot-lab-concurrent` share one experiment manifest, and a finished `run.json` or run folder replays its recorded job; `scripts/check_documented_commands.py` checks every documented command against the source at a revision - at `7ae8c978` all 260 checkable commands name existing packages, launch arguments, executables, scripts and flags ([receipt](docs/status/evidence/v13-commands-manifests-2026-12-19/README.md)). **2026-12-26 (measured as a start-up check, not missions):** all 66 documented launches come up and stop cleanly, each in its latest run, and 89 documented nodes and tools start or print help. This exposed wrong tutorials, two crashes in the perception nodes, and launches that ran AMCL when RTAB-Map was asked for; all are fixed ([receipt](docs/status/evidence/v13-documented-launches-2026-12-25/README.md)). The [support matrix](docs/status/evidence/support-matrix-2026-12-26/README.md) now counts whole rounds: 686 cells, with 654 passed, 11 mixed, 20 failed and 1 not tested. Nine wheeled robots with working speed limits passed 33 of 47 `nav_obstacle` missions; Husky and TIAGo failed most; with fixes, Husky passes 10 of 12 and TIAGo 3 of 9 (PyBullet only). With a stronger wheel servo TIAGo then passes 3 of 3 on MuJoCo; the slow turn on Isaac is open. The generated arena maps drew obstacles 5–10 cm too large and are redrawn. On the true-size map seven robots pass 28 of 33, because the TurtleBot 3 and 4 kept too little distance from obstacles; with a wider margin they pass 25 of 25. Husky passes 9 of 9 there on MuJoCo, PyBullet and Isaac but 0 of 6 on Gazebo, where it turns about a point 0.2 m behind its centre; with a small wheel slip there it passes 6 of 6 on Gazebo too (January 1). The B2 passes 5 of 6 on MuJoCo and 2 of 3 on Isaac there; AMCL jumped during a turn on Isaac (new settings for this room, not measured yet) and its leg odometry jumped on MuJoCo when a foot landed (reduced in replays). With both changes 8 of 12 passed on December 27: MuJoCo 4 of 6, Isaac 4 of 6. On Isaac the planner ignored the robot's length near a wall; it now plans with the real outline there and passes 6 of 6 on Isaac (December 31). Four older failing cells were repeated: the four-wheel-steer crab goal passes 3 of 3, Bumperbot's office 4 of 6 on Gazebo, ANYmal's stop 2 of 3 and the CELISCA vacuum 0 of 3. In its second round the office passes 5 of 6 on Gazebo, 3 of 3 on MuJoCo, 1 of 1 on PyBullet and 0 of 1 on Isaac: its map lacked the panels inside the table, which the lidar sees; they are drawn now, and the third round passes 13 of 13 on the four simulators. The vacuum's second round is 0 of 3 again: on Gazebo the lab's walls held from one side only, and the robot slipped into one. Three staged wall pushes passed. All three room trials failed controller activation. The longer timeout restored motion (1.06 m). The hour expired at 0.085× real time. [5 ms pushes](docs/status/evidence/repeats-2026-12-29/step5-dec31.json) passed 3/3 at median 0.426×. [Room trials](docs/status/evidence/repeats-2026-12-29/rooms-dec31.json) docked 2/3. Oomwoo then [docked 3/3 with bounded recovery](docs/status/evidence/repeats-2026-12-29/rooms-stall-local-dec31.json) on the same Gazebo room pair at 92.5–95% coverage. The new GUI demo passed command tests. Check a full GUI run ([round](docs/status/evidence/v13-failing-cells-2026-12-26/README.md)). Full release qualification remains. |

---

## 5. Task specifications

### R0 — R4: foundation (done)

Preserve these completed baselines and their scoped contracts. R1.3's setup
baseline passes at ecaaa133 (run 43155923238). November 14's tier repair also
passes published CI at `31db2d73` (run 43562150247). The November 20 fast
tier fix keeps the four ROS-import tests in sourced integration and
accounts for terrain fixtures without saved 2D maps. Details and evidence are in the
[archived roadmap](docs/status/archive/ROADMAP-2026-11-10.md#r0--documentation-recovery).

| Task | Result | Keep in mind |
|---|---|---|
| R0.1, R0.2 Documentation recovery | Audited baseline and truthful docs | — |
| R1.1 Entry points and paths | Installed executables, package-share asset paths | No developer home paths |
| R1.2 Test tiers | Fast / physics / integration / mission tiers | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` locally |
| R1.3 CI | Published `31db2d73` passes all tiers, 25-package build and registry. November 20 repair awaits a full published run | [November 14 baseline](docs/status/takeover-2026-11-14.md) · [November 20 diagnosis](docs/status/evidence/ci-fast-2026-11-20/README.md) |
| R2.1–R2.3 Simulator contracts | `/clock` in every adapter; one TF owner per edge; `/robot_lab/ready`, `/health`, `/reset` | Offline fallback is never success |
| R3.1–R3.3, R3.5 Composition | Canonical IDs, typed validation, one resolver/executor, scenario and experiment catalogs | The CLI and GUI must produce the same manifest |
| R3.4 GUI resolver | GUI uses the same resolver; seven algorithm slots; right-hand control column | State `active` in the ledger: keep the GUI tests green |
| R4.1–R4.3 Reference experiment | Lifecycle with truthful outcomes, measured metrics, first planner comparison | — |
| R5.1 Bumperbot/Labbot | Both bases drive, map and navigate | Repeats are V2 |
| R5.4 PX4 X500 flight | Native PX4 v1.16.2 takeoff/hover/waypoints/landing/failsafe | — |
| R8.2 Isaac host | Isaac qualified on this Jetson for named cells | — |

### R3.6 — External robot assets in normal Launch

- **State:** partial · **Priority:** I15 · **Depends on:** R3.1, R3.4
- **Goal:** every robot found in the requested open-source catalogs
  (robot-assets, URDFHub, MuJoCo Menagerie, robot_descriptions) is installed
  with its license and shown in the GUI. Each one is either controllable, or
  clearly marked display-only with the reason.
- **Have:** 152 robot profiles in 82 families. TurtleBot 3/4, Husky and the
  Menagerie Panda are fully controllable on four backends. Native Registry 3D
  preview. Source variants are grouped under parent families.
  [Asset guide](docs/ASSET_EXTENSION_GUIDE.md).
- **Done 2026-11-14:** every display-only profile shows a reason derived from
  its own source model (`display_reasons.py`, GUI model details; 77 profiles:
  51 floating legged without a policy, 19 URDFs without a control interface,
  3 floating without a base controller, 2 free-flyers, 2 without usable
  actuators). The native position servo accepts unnamed vendor actuators,
  enabling Menagerie Lite6 and Google Robot jogging (validation pending).
- **Done 2026-11-18 (implemented, experimental): Kinova Jaco 2.**
  `urdf_lab_servos` and the articulation contract accept a continuous joint
  as a position channel when its source `<limit>` declares a finite range
  (Kinova: ±2π; Fetch and PR2 declare none. Since December 26 a profile can
  name such joints as rate-controlled, as the PR2 does). Joints whose
  range excludes 0 spawn at their clamped home on MuJoCo and PyBullet
  (`URDFArticulation.spawn_positions`); before this the Jaco started out of
  bounds and the contract refused every command. MuJoCo screen passes
  (0.028 rad, Stop and heartbeat hold); on PyBullet joint 4 overshoots to a
  0.082 rad steady error. Cause found December 23: Bullet's default 1 kg on
  the inertia-less end-effector link; at the source mass PyBullet passes 3/3
  ([P9](docs/status/evidence/p9-pybullet-source-mass-2026-12-23/README.md)).
  [Receipt](docs/status/evidence/r36-kinova-2026-11-18/README.md).
- **Done 2026-11-15 (implemented, experimental):**
  - **Booster T1:** walks with the vendor's own policy on the vendor's MuJoCo
    model (booster_gym `T1.pt`, `robot_lab_mujoco.booster_policy`).
  - **Unitree G1/H1/H1_2:** their vendor policies were already wired but were
    still listed as display-only; they are now counted as controllable.
  - **Walking screen:** in a screen through the operator input path, all four
    stayed up with no fault. T1 and G1 track 0.12 m/s within 0.02 m over
    6 s, H1 tracks forward poorly, and all four turn 1.2–1.4 rad of the
    1.5 rad requested.
  - **Display-only profiles:** 77 → 73. Display reasons now name a
    controllable sibling model in the same family (12 profiles).
  - **Asset audit:** `scripts/robot_asset_audit.py` checks license, meshes,
    textures and skins for all 163 profiles. 114 are ok; 48 robot_assets
    models ship no license, and one vendor copy lacks its OBJ materials
    ([evidence](docs/status/evidence/r36-vendor-controllers-2026-11-15/README.md)).
- **Done 2026-12-23 (implemented, experimental): five MuJoCo Playground
  policies.** Apptronik Apollo, Berkeley Humanoid, Unitree Go1 and G1 and
  Booster T1 walk with the published ONNX joystick policies on the models
  they were trained on (`robot_lab_mujoco.playground_policy`, MuJoCo
  Display). 15/15 walking screens and 50/50 tracking runs without a fall.
  G1 drifts forward at 0.13 m/s with no command, Go1 ignores commands of
  0.12 m/s and hardly turns on the spot, and Apollo steps 0.79 m forward
  when it starts. The policies read the simulator's true base velocity
  ([receipt](docs/status/evidence/r36-playground-policies-2026-12-23/README.md)).
- **Done 2026-12-23 (implemented, experimental): Adam Lite, Fourier N1, a
  soccer robot and two drones.** The two humanoids walk with their vendors'
  policies. The robot soccer kit drives, and the Skydio X2 and Crazyflie 2 fly,
  with lab controllers (`omni_drive`, `native_flight`; MuJoCo Display). 9/9
  walking and driving screens and 30/30 tracking runs finished without a fall,
  and 6/6 flight screens passed. Adam Lite reaches 60 to 70 % of the commanded
  speed and steps 0.54 m forward when it starts. The drones use the simulator's
  true pose ([receipt](docs/status/evidence/r36-native-motion-2026-12-23/README.md)).
- **Done 2026-12-23 (implemented, experimental): Spot, ANYmal B and ANYmal C.**
  They walk with NVIDIA's published Isaac Lab policies on the Menagerie models
  (`robot_lab_mujoco.isaaclab_policy`, MuJoCo Display). 9/9 screens and 33/33
  tracking runs finished without a fall. Spot ignores 0.12 m/s and sideways
  commands, and ANYmal B hardly turns on the spot. The policies read the
  simulator's true base velocity ([receipt](docs/status/evidence/r36-isaaclab-policies-2026-12-23/README.md)).
- **Done 2026-12-24 (implemented, experimental): Barkour v0 and vB, ROBOTIS
  OP3 and ToddlerBot 2XC.** The first three walk with policies trained in this
  lab, ToddlerBot with the policy its project publishes (MuJoCo Display). 12/12
  screens and 44/44 tracking runs finished without a fall. Barkour v0 ignores
  0.12 m/s, vB hardly reverses at that speed, OP3 hardly sidesteps, and
  ToddlerBot curves while walking ([receipt](docs/status/evidence/r36-last-walkers-2026-12-24/README.md)).
- **2026-12-27 (Cassie and ToddlerBot 2XM measured, arms experimental): Cassie,
  the PR2's arms and the NASA R2's upper body and foot gripper.**
  - **Cassie** walks with Oregon State's published apex policy on MuJoCo
    Display. It drives only the ten motors; the leg springs stay passive.
    It passed 3 of 3 flat-floor screens and follows up to 1 m/s
    ([results](docs/status/evidence/r36-cassie-2026-12-26/)).
  - **ToddlerBot 2XM** walks with the policy of the 2XC, because its project
    publishes none for it. The links are the same; the servo constants are
    the 2XM's own and the right hip roll is mirrored. It passed 3 of 3
    flat-floor screens and tracks like the 2XC, which curves to the right
    ([results](docs/status/evidence/r36-toddlerbot-2xm-2026-12-26/)).
  - **PR2** gets lab servos on 20 joints, on a fixed base. A second variant,
    `asset_pr2_drive`, also drives: four steered casters with two wheels each
    move it in any direction on MuJoCo, PyBullet and Isaac. Its shoulder lifts
    get 80 instead of 30 N·m, because the source leaves out the springs that
    carry the arms. It drives, moves all 20 joints and passed 3 of 3 missions
    on each of the three (December 27). Four missions of the first round
    failed without its navigation settings, which were not installed; the
    wrist rolls failed on MuJoCo until their servo was softened. On Isaac its
    swaying arms used to stop the base; with that changed it drives at 99 %
    instead of 56 % of the commanded speed, but passed only 2 of 3 missions
    in that round, because its casters blocked the base for seconds at a time.
    With that corrected it passed 3/3 on Isaac and PyBullet (December 28) and
    on MuJoCo (December 31), so the caster fix is confirmed.
    TIAGo's slow turning on Isaac has another cause: physics at 240 Hz helps most of six changes
    tried, but does not remove it
    ([results](docs/status/evidence/r36-pr2-drive-2026-12-26/README.md),
    [Isaac round](docs/status/evidence/r36-isaac-drive-hold-2026-12-26/README.md),
    [casters](docs/status/evidence/r36-pr2-casters-2026-12-27/README.md)).
  - **R2:** three upper-body models get servos on 18 joints each. The waist
    and neck use 100 N·m chosen by the lab, because the source gives a
    placeholder. The left foot gripper gets 3 joints on a stand. First round of
    these four and the fixed PR2 (December 27): 4 of 15 screens passed, all on
    PyBullet. After five corrections the other 11 passed too (December 28)
    ([results](docs/status/evidence/r36-lab-servos-2026-12-26/README.md)).
  - **EVE R3** stands on two wheels and a rear ball, so it needs no balance controller;
    the earlier note here was wrong. The motor limits are lab values. The leg is one
    lift channel, because leaning can tip the robot over. First round: driving and
    `nav_obstacle` 3/3 on MuJoCo and on PyBullet. The arm screens failed there
    (9 joints on MuJoCo, 1 on PyBullet), and on Isaac the robot falls over at
    rest. After the windowed base-motion interlock both arm screens passed 19/19.
    On Isaac the wheels had taken over the zero friction of the rear ball; that
    is corrected and EVE stays upright, but on December 27 it still crept and turned while standing
    and passed 0/3 missions there. With physics at 240 instead of 60 Hz it stands still
    and passes the arm screen 19/19, the drive check and 3/3 missions (December 31), at
    about a fifth of real time
    ([results](docs/status/evidence/r36-eve-2026-12-26/README.md)).
  - **Valkyrie:** the complete robot moves all 58 limited joints while it
    hangs by the pelvis. It does not stand or walk. The joint screen passed on
    MuJoCo, PyBullet and Isaac; MuJoCo needed a fix first, because the fixed pelvis
    collided with its own hips
    ([results](docs/status/evidence/r36-valkyrie-2026-12-26/README.md)).
- **Remaining implementation:**
  - **December 26 inventory.** Run `python3 -m robot_lab_utils.display_reasons`
    after sourcing the workspace. Of 58 display-only profiles, 43 are
    selectable and 15 are inspection entries. Two selectable families
    lacked a controlled variant then. Fetch and Ginger now have local
    fixed-base arm variants. The source profiles stay display-only. The January 1 inventory found a controlled variant in each selectable family. That can mean arm control alone. The counts measure installed interfaces only.
  - **Locomotion.** Of 43 profiles needing locomotion, 36 are selectable.
    Valkyrie still needs a walking policy: its joint control only works
    while the robot hangs. Its first training learned to
    balance but ran forward whatever the command. After a second one, with a
    wider tracking tolerance, it stands still when told to, but walks too
    slowly, turns unevenly and fell once when walking backward. GPU retraining failed tracking on seven of nine commands.
    Two further runs on January 2 never fell, but still miss three and four of the nine: the last one
    backs up at 0.27 m/s when told to stand and turns too slowly, so no policy was added
    ([result](docs/status/evidence/r12-valkyrie-walk-2026-12-26/README.md#results-january-2)). The next run, r7, gives both
    networks the last 15 observations and the critic the true speed
    ([rules](docs/status/evidence/r12-valkyrie-walk-2026-12-26/README.md#fifth-attempt-r7-earlier-observations-and-a-critic-that-sees-the-speed)). The full NASA R2 stays
    without one: its legs are climbing arms for weightlessness. It can stand
    in a static check, but one leg then needs 79 % of its torque
    ([check](docs/status/evidence/r36-r2-legs-2026-12-26/README.md)). Cassie and
    both ToddlerBots walk as `policy_*` profiles; their other profiles stay
    display-only.
  - **Source interfaces.** Seven URDFs lack a control interface. Two are
    selectable. [Local fixed-base adapters](docs/ASSET_EXTENSION_GUIDE.md#local-fetch-and-ginger-arm-controls)
    are implemented for both. Fetch supplies effort and speed limits for
    its continuous rolls, which now use velocity control. Ginger supplies
    no limits, so the separate lab model has explicit travel, rate and
    torque limits. Require motion, Stop and watchdog screens before
    enabling each backend. [Bench and GUI screens](docs/status/evidence/r36-local-arm-bench-2026-12-27/README.md#december-29-controls-and-gui)
    passed on PyBullet and MuJoCo for Fetch and on PyBullet, MuJoCo and
    Isaac for Ginger in Display on `nav_empty`. Isaac Fetch passed the
    [December 30 fixed-base screen](docs/status/evidence/r36-local-arm-bench-2026-12-27/isaac-fixed-2026-12-30.json).
    The [mobile Fetch adapter](docs/ASSET_EXTENSION_GUIDE.md#mobile-fetch)
    passed on MuJoCo, Isaac and PyBullet. Local registrations keep models
    and evidence outside the log directory on the SSD. Source redistribution
    remains unresolved.
    The other five are R2 inspection entries with placeholder joint
    efforts. Kinova already has [measured control](docs/status/evidence/r36-kinova-2026-11-18/README.md).
- **How to do it:**
  1. List display-only profiles: `src/robot_lab_robots/config/robots.yaml`
     and the provisioned registry (`scripts/provision_extension_assets.py`,
     `robot_lab_utils/installed_assets.py`).
  2. For each family, find the vendor's own control interface (ros2_control
     YAML, MJCF actuators, published policy). Reuse it through the existing
     native adapters (`robot_lab_mujoco/native_*`, `robot_lab_adapter/`).
  3. Provision one model at a time: `scripts/provision_extension_assets.py
     --kind robots --source <src> --entry <id> --no-download`. Never run upstream install scripts.
  4. Enable the GUI mode only after a real joint-state and motion check on the backend.
- **Done when:** each listed robot shows provenance, license and either
  working control or a visible reason why not.
- **Validation later:** per-model motion and mission checks (V6, V11).

### R5.2 — Go2 quadruped locomotion

- **State:** partial · **Priority:** I13 · **Depends on:** R5.1
- **Goal:** Go2 walks, turns, stops, recovers from falls and crosses terrain
  on every backend, then maps and navigates.
- **Have:** rl_sar policies walk on flat floors in MuJoCo, Gazebo and Isaac.
  Navigation passes `nav_obstacle` 3/3 on each (2026-12-23, `go2_moe_cts`).
  Leg-odometry SLAM holds 4.5–7.1 cm. Fall detection is implemented.
  Retained negative results: himloco and the lab-trained policies stop at the first
  stair, and the early get-up attempts failed (nominal pose, ported learned actor,
  support-transfer roll).
  [Go2 tutorial](docs/tutorials/go2.md); full history in the archive.
- **Done 2026-11-14 (implemented):** a `get_up` training task (starts from
  physics-settled collapsed poses, staged upright/height/pose rewards) and a
  stairs terrain with a legged_gym-style rise curriculum (2–18 cm) in
  `legged_training.py` / `legged_train.py` and the GUI Training page; the
  rough-terrain curriculum now really rewrites the heightfield.
- **Remaining implementation:**
  - train and screen the get-up and stairs policies (screens: 60 N collapse,
    `terrain_stairs`). The first Go2 `get_up` policy (1500 iterations, 18 M
    steps) stood in 1 of 10 trials from collapsed poses, as did the
    iteration-1050 checkpoint. It never recovers the recurring pose tilted
    past 90° ([evidence](docs/status/evidence/go2-get-up-2026-11-14/README.md)).
    Roll-over shaping (`get_up_roll`, 2026-11-17) stands 2 of 10; the same side-lying pose remains
    ([receipt](docs/status/evidence/go2-get-up-roll-2026-11-17/README.md)).
    **Done 2026-11-17 (get-up half of the done-when, MuJoCo):** training continued to 6000
    iterations (r2) stands 29 of 30 collapsed starts over three seeds (r1: 7 of 30). In a normal
    MuJoCo launch (`legged_policy:=<dir>`, `scripts/screen_get_up.py`) it gets up from its side
    (0.5 s) and back (1.4 s), and after 200 N and 400 N pushes that flip it (1.5–3.3 s). The 60 N push
    no longer topples it. The policy controller no longer safe-stops get-up policies on tilt.
    [Receipt](docs/status/evidence/go2-get-up-roll-r2-2026-11-17/README.md);
  - Done 2026-11-17: walk → get-up → walk switching (`legged_recovery_policy:=<dir>`): after
    200 N and 400 N pushes the vendor walking policy hands over to the get-up policy, is upright in
    2.7 s, resumes and walks 0.8–1.4 m on a 0.3 m/s command (MuJoCo);
  - Done 2026-12-24: get-ups on Isaac and Gazebo, see the end of this list;
  - stairs (the other half of the done-when). **2026-11-18: not passed.** r2 stairs training
    (curriculum against the commanded distance) reached 10 cm rises. In a normal MuJoCo launch
    (`scripts/screen_stairs.py`) neither it nor the vendor policy climbs the 18 cm
    `terrain_stairs` or the new 10 cm `terrain_stairs_low`. Every policy stops at the first
    step, and the trained gait keeps one front foot raised. r3 (resumed from the evenly trotting
    `go2_walk_r3`; curriculum level 0.7, 13 cm) walks straight to the first 10 cm step with
    `screen_stairs.py --hold-line`, puts its front feet on it and freezes. r4 (30 % of
    episodes start 0.3 m before a riser) reached only level 0.4 and stops 0.45 m short of
    the first step. All four policies are blind (no terrain observation). r5 (11-19) adds a
    height-scan observation (MuJoCo ray-cast in deployment): it walks 5.97 m on flat ground
    and keeps stepping at the 10 cm riser (base rises 7 cm) but does not climb. r6 (r5 plus
    30 % riser starts, 3000 iterations) also fails: its curriculum stalls at level 0.5 (10 cm)
    and it rises 8.5 cm at the 10 cm riser with 0 steps; flat 5.72 m in 15 s. Stairs is
    time-boxed again; next would be course-like 1.1 m treads or GPU-scale training.
    [Receipt](docs/status/evidence/go2-stairs-r2-2026-11-18/README.md).
    **Done 2026-12-23 (stairs half of the done-when):** `go2_moe_cts` from
    [go2_rl_lab](https://github.com/wty-yy/go2_rl_lab) (MIT) is blind and climbs the 18 cm flight:
    MuJoCo 12/12 at 0.4-0.8 m/s with effort and foot contact recorded ([receipt](docs/status/evidence/go2-stairs-moe-cts-2026-12-23/README.md)); himloco 0/12.
    Up to the deck and up-and-over at 0.6 m/s: MuJoCo passes, Isaac 6/6, Gazebo 6/6 ([receipt](docs/status/evidence/go2-stairs-backends-2026-12-23/README.md));
  - Done 2026-12-23: `go2_moe_cts` is the default walk policy. It turns on the spot on three
    simulators and passes `nav_obstacle` 9/9 ([receipt](docs/status/evidence/go2-moe-cts-walk-2026-12-23/README.md));
  - Done 2026-12-23: the get-up hand-over works between policies with different joint gains. In
    MuJoCo the default walk got up in 15 of 18 falls and walked again each time; three stayed down.
  - Done 2026-12-24: after 5 s on the ground the controller retries. The Go2 got up in 18 of 18 falls
    on MuJoCo, Isaac and Gazebo ([receipt](docs/status/evidence/go2-get-up-backends-2026-12-24/README.md)).
    The G1 got up in 22 of 22 on MuJoCo and Isaac with the open-source g1-getup-rl policy (MIT)
    ([receipt](docs/status/evidence/g1-get-up-2026-12-24/README.md)).
  - Measured offline 2027-01-02, 40 falls each on open floor, beside a wall, in a corner, beside a block, on
    stairs and on a slope: the Go2 got up from all 240, the G1 from 40, 37, 30, 32, 25 and 7
    ([results](docs/status/evidence/r52-get-up-obstacles-2027-01-02/README.md)). Queued: 66 falls on the running
    lab, and a small change to the G1's retry pose. Open: the G1 on slopes, which
    needs a policy trained there; it stood up where it ended on up to 7 degrees (30 of 49) and hardly beyond (4 of 71).
- **How to do it:**
  1. Train `push_recovery` and a get-up task with `legged-train`
     (`robot_lab_adapter/legged_training.py`, `ppo.py`) in MuJoCo, starting
     from the measured collapsed poses (the support-transfer evidence has them).
  2. Train with the rough heightfield and a stair curriculum: extend
     `legged_training.py` terrain options to steps, raising height over training.
  3. Hand each exported policy to Launch with `legged_policy:=<dir>` and run
     the existing screens: drive screen, `terrain_stairs` runner and the 60 N perturbation case.
  4. Keep GUI velocity/SLAM/navigation modes for terrain disabled until those screens pass.
- **Done when:** a measured get-up from the 60 N collapse, and a stairs
  traversal with tracked contact/effort on a named backend.
- **Validation later:** per-backend repeats; navigation on other maps (V4).

### R5.3 — Berkeley Humanoid Lite balance and walking

- **State:** implemented (done-when met 2026-12-23) · **Priority:** I13 · **Depends on:** R5.1
- **Goal:** BHL stands, walks, turns on the spot and stops reliably.
- **Have:** MuJoCo effort control with watchdog/reset. The ONNX policy walks
  forward and stops. With the upstream policy a held turn stalls after about
  2 s. This is a policy fixed point; actuator rate, filters and contact fixes
  were all tried and ruled out. GUI checkbox `bhl_enable_policy`.
- **Done 2026-12-23 (implemented, experimental):** the default is now a published
  fine-tune (`f3_v1` of promaaa/firefighter-robot, MIT) with a yaw servo and a
  forward scale. ±0.3 rad/s turns hold for 60 s and 0.25 m/s walks for 40 s (3/3).
  Open: one fall in 17 walk starts; reverse barely moves
  ([receipt](docs/status/evidence/r53-bhl-fork-policy-2026-12-23/README.md)).
- **Walk start, 2027-01-02 (implemented, experimental; live round queued):** offline, the gains that hold the robot
  before the policy takes over make the legs sway when joint states arrive a few milliseconds late. The controller now
  starts with softer gains: 1 fall in 50 offline starts instead of 23. Forty-six live runs decide whether they stay
  ([cause and rules](docs/status/evidence/r53-bhl-start-sway-2027-01-02/README.md)).
- **Earlier plan (retraining, no longer needed for the done-when):** retrain the BHL policy in the target domain.
  Add BHL to `legged_training.py` with its observation/action/PD contract,
  then train `walk` and `turn_in_place`. Not done on 2026-11-14: BHL has no
  rl_sar policy contract and deploys through `humanoid_policy_controller`
  (commands-first observation order), so the trainer needs a BHL contract
  template plus an export path to that controller first.
- **How to do it:**
  1. Read the source policy contract in `src/robot_lab_robots/berkeley_humanoid_lite/` and the
     humanoid controller in `robot_lab_adapter/`.
  2. Add a BHL robot spec to `legged_training.py`, built from the bridge's own MJCF import.
  3. Train and export, then check with the existing GUI drive path
     (`/key_vel` → twist_mux → policy) and `analyze_turn_gait.py`.
- **2026-11-15 (implemented, experimental; not passed):** the BHL trainer contract,
  BHL-order export with `bhl_policy_dir:=`, the upstream `humanoid_walk` rewards, a warm start
  from the vendored actor and `scripts/bhl_policy_screen.py`. Four CPU runs: from scratch, the
  policy stands but never steps (r1 and r2). Warm-started from the vendored actor, it degrades at
  the first actor updates (r3 and r4); the vendor policy lasts only 4–6 s per episode under
  random commands in the training environment.
  [Receipt](docs/status/evidence/r53-bhl-training-2026-11-15/README.md).
- **2026-11-20 (not passed):** a fixed-rate fine-tune (`--desired-kl 0`, lr 3e-5, std 0.05; r5) still
  collapses at the first actor update (KL ~1000). Corrected reading: the vendor policy turns the right
  way in the training environment (+1.0 rad in 12 s at +0.3) and stalls at −0.3 as in deployment, so the
  environment reproduces the problem ([receipt](docs/status/evidence/r53-bhl-finetune-2026-11-20/README.md)).
- **Done when:** a held ±0.3 rad/s turn and a sustained walk track their
  commands in MuJoCo, with no stall.
- **Validation later:** Gazebo/Isaac transfer; terrain (V4).

### R5.5 — Ackermann, rear-steer and anti-Ackermann cars

- **State:** partial · **Priority:** I14 · **Depends on:** R5.1, R3.3
- **Goal:** three steering geometries drive, park, slalom and navigate with
  correct turning limits on every backend.
- **Have:** distinct steering geometries verified by joint traces. The obstacle
  mission passes 35/36 over seeds 1–3 on four backends. Watchdogs pass.
  The car course with footprint, curvature and heading checks exists
  (`scripts/sim_car_course.py`, `src/robot_lab_maps/tools/gen_car_course.py`).
  With the forward/reverse heading shuffle plus straight depth trim
  (`car_alignment.py`) it passes 10 of 12 cells (round 62; Gazebo rear-steer
  and Isaac anti-Ackermann abort in the slalom).
- **Done 2026-11-14 (implemented, unit-tested):** the shuffle and trim as a
  reusable runtime, `car_parking.py`, started with car navigation
  (`/car_parking/command` park/cancel, estimate-based report).
- **GUI continuation (2026-11-14, Codex):** normal Drive-panel target fields,
  estimated-pose copy, explicit Park/Cancel, feedback errors and manual/Stop
  cancellation. Runtime now binds requests to the current instance, waits for
  active Nav2, enforces a whole-operation budget and operator lease, requires
  fresh transforms/costmap, checks the swept source footprint and reports
  failure outside final tolerances. Late accepted goals are canceled too.
  [Guide](docs/tutorials/car-parking.md) ·
  [Source/check scope](docs/status/car-parking-gui-2026-11-14.md).
- **Done 2026-11-15 (implemented, experimental):** the two slalom aborts.
  RPP's 0.8 m lookahead cut the S-curve round cone 0 and left 5–6 cm of
  clearance. The car lookahead is now 0.6 m (1.25 × the turning radius), and
  the recovery drives forward on its heading when the back-up is blocked.
  All 12 cells pass, plus a Gazebo anti-Ackermann repeat (13/13), with
  0.08–0.14 m slalom clearance and the bay within 0.10 m and 4.5°
  ([evidence](docs/status/evidence/r55-car-course-2026-11-15/README.md)).
- **Remaining implementation:** none known. The forward escape is
  implemented, but it has not yet recovered a car in a run.
- **How to do it:**
  1. Add a yaw-aware goal checker (or enable `stateful` yaw tolerance) in
     the car Nav2 configs (`src/robot_lab_navigation/config/`).
  2. Add a final parking manoeuvre: a short reverse/forward Reeds–Shepp or
     three-point segment to the bay pose, respecting the minimum turning radius.
     Put it in the car controller (`src/robot_lab_controller/`) or as a BT action.
  3. Fix the rear-steer/anti-Ackermann wording in the GUI and tutorials.
- **Done when:** the car course passes with heading inside its limit on a
  named backend for all three geometries.
- **Validation later:** all 12 course cells, repeats, mapping/localization (V3).

### R5.6 — Four-wheel steering and mecanum

- **State:** partial · **Priority:** validation V3 (no missing code known)
- **Goal:** 4WS (Ackermann, crab, in-phase, pivot) and mecanum drive and
  navigate precisely on every backend.
- **Have:** obstacle missions pass in all 20 pattern/backend cells. Crab and
  in-phase pass 24/24 after backward sampling. SLAM holds 1.1–2.5 cm.
  Gazebo mecanum rollers slip (1.02 m odometry RMSE when strafing).
- **Remaining implementation:** none known. The roller slip is a candidate fix
  (contact parameters) if validation confirms it.
- **Done when:** strict final pose, contacts, cancellation, second goals, command
  loss, reset and longer mapping pass for every pattern and backend.

### R5.7 — Manipulators and motion planning

- **State:** partial · **Priority:** I7 · **Depends on:** R3.6, R2.2, R3.4
- **Goal:** arms jog, plan (MoveIt) and pick/place real objects on every backend.
- **2026-12-27 (first round):** the Robotiq 2F-140 on the FER
  (`asset_robotiq140_fer`), a second mimic linkage. It accepts objects 10 to
  115 mm wide. The map `arm_pick_place_wide` holds a 100 mm box that the
  2F-85 cannot grip. It placed the cube and the box 10 of 10 times each on
  MuJoCo and Isaac, 9 of 10 on PyBullet and never on Gazebo, where the fingers
  pressed into the part. After the fixes the four failed rounds ran again:
  the cube passed 10 of 10 on PyBullet; the box got 9 of 10 there, and Gazebo 8 of 10 cubes
  and no box. [Results](docs/status/evidence/r57-robotiq140-pick-place-2026-12-26/README.md).
- **2026-12-25:** the UMI gripper on the FER made the same cube moves on all
  four simulators, 70/70 with four seeds on Gazebo. The cube still slips up to
  a few millimetres in the hand on Gazebo, cause unknown.
  [Receipt](docs/status/evidence/r57-umi-pick-place-2026-12-25/README.md).
- **2026-12-24:** the YuMi's right arm moved the cube to ten random targets on
  all four simulators, 40/40 within 2 mm. The left arm stays parked. The
  re-check found the 2F-85's cube creeping on Gazebo; with the finger coupling
  fixed, four seeds pass 40/40 there within 0.4 mm.
  [Measured runs](docs/status/evidence/r57-yumi-pick-place-2026-12-24/README.md).
- **2026-12-24:** the URDF Panda carries its own weight on Isaac. Its worst
  placement error over 20 moves fell from 6.7 to 0.6 mm.
  [Measured runs](docs/status/evidence/r57-panda-isaac-gravity-2026-12-24/README.md).
- **2026-12-24:** the Robotiq 2F-85 on the FER, a linkage gripper, moved the
  cube to ten random targets on all four simulators, 40/40 within 2 mm. The
  planner now follows pads that travel on an arc.
  [Measured runs](docs/status/evidence/r57-robotiq-pick-place-2026-12-24/README.md).
- **2026-12-24:** the URDF Panda moved the cube and an off-centre part back
  and forth to ten random targets each on all four simulators, 80/80 within
  10 mm and 5 degrees. Gazebo needed torsional friction in the grip and a
  servo that does not jump. [Measured runs](docs/status/evidence/r57-repeat-offcentre-2026-12-24/README.md).
- **2026-12-19** The URDF Panda placed both the octagon and arch with
  RGB-D on MuJoCo, PyBullet, Isaac and Gazebo Fortress. The Fortress
  camera needs the OBJ appearance setting and pixel-center correction.
  The octagon finished 32 mm from target center but inside the support. [Measured runs](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md).
- **2026-12-17:** the URDF Panda used its overhead camera to locate a
  two-part stepped payload from the post lid and rectangular foot. The
  normal GUI completed a supported placement in MuJoCo and PyBullet.
  [Trials and scope](docs/status/evidence/r57-stepped-rgbd-2026-12-17/README.md).
- **Have:**
  - Native Panda: joints, Home, Stop, trajectories, MoveIt Cartesian targets
    and a physical cube grasp.
  - Thirteen native fixed arms with KDL/OMPL planning; UR5e and SO101
    reaches measured.
  - Cartesian Servo controls (`robot_lab_gui/servo_controls.py`).
  - Measured Panda object attachments.
  - November 13: explicit measured free-box selection, source-width/padding
    grasp candidates and GUI approach/grasp/lift planning through existing
    collision-aware Panda IK/OMPL; acknowledged canonical-world scene updates.
    Fourteen focused checks, four package builds and an installed widget
    protocol smoke pass; the new full physical object mission is pending.
    [Scope and guide](docs/status/arm-objects-2026-11-13.md).
  - November 14: measured fixed-box support selection and explicit placement
    above/lower plans, computed from the acknowledged grasp transform and
    projected object footprint. Source/plant and actual scene ACK gates remain.
    [Implementation and checks](docs/status/support-placement-2026-11-14.md).

  - November 17 (Claude): **URDF-arm pick and place on PyBullet and MuJoCo.**
    The robot_assets Franka Panda is controlled through the shared URDF
    articulation contract on PyBullet, MuJoCo and Isaac (screens pass on all
    three). A backend-neutral planner (`robot_lab_mujoco/arm_pick_place.py`,
    private MuJoCo kinematics/collision model) and executor
    (`urdf_pick_place.py`) pick a loose cube and place it on a table, judged
    by simulator truth. The GUI arm page has a **Pick / place** section. One
    GUI run passes on PyBullet (22.2 s) and one on MuJoCo (20.5 s): **the
    done-when is met for this arm.** Fixed-base URDFs are welded on
    MuJoCo/Isaac, the finger coupling is mechanical, and loose world objects
    publish on `/simulation/free_bodies`.
    [Guide](docs/tutorials/urdf-arm-pick-place.md) ·
    [receipt](docs/status/evidence/r57-urdf-arm-pick-place-2026-11-17/README.md).

  [Native arm guide](docs/tutorials/native-arm-planning.md).
- **Side strategies (2026-11-14, Codex):** Top/Side/Top + side geometry candidates,
  physical-width projection, explicit open/detached retreat plans and strategy
  invalidation in the existing GUI. All paths still require existing IK/OMPL
  and separate execution. [Takeover receipt](docs/status/takeover-2026-11-14.md).
- **Remaining implementation:**
  - Done 2026-11-18 (implemented, experimental): upright cylinders. The
    planner grips a cylinder across its diameter (`Box.shape`); URDF Panda
    pick and place of a 50 × 90 mm can passes on MuJoCo (28.8 s), PyBullet
    (24.0 s) and Gazebo (25.2 s) in the new `arm_pick_place_can`.
    [Receipt](docs/status/evidence/r57-cylinder-pick-place-2026-11-18/README.md);
  - 2026-11-20 (implemented, experimental): lying cylinders use the measured
    axis to choose a diameter grasp and check the whole oriented footprint
    on the destination table. The fixed-arm GUI fixture has an upright and
    side-lying variant. Isaac has a centred free-cylinder adapter. Private
    Panda planning passes for both orientations. Done 2026-12-24: the lying
    can is picked and placed 3/3 on each of the four simulators, with rolling
    resistance, coupled Panda fingers in Gazebo and grasp contacts in MuJoCo.
    Other robots with coupled fingers have not opted in to the Gazebo coupling.
    [Receipt](docs/status/evidence/r57-can-side-2026-12-24/README.md);
  - 2026-11-21: URDF pick/place composes measured poses with the SDF
    link and collision frames for loose boxes and cylinders. The planner
    and release checks use the resulting collision centre. Drop supports
    require level collision boxes. Isaac authors offset colliders under a
    separate rigid model frame. On Isaac Sim 6.0.1, a stage fixture confirmed
    the translated and rotated collider pose, mass and material binding
    for both shapes. Live offset-object missions remain pending.
  - 2026-11-21: the private arm scene keeps collision boxes, spheres and
    cylinders, including large walls and multiple primitive colliders in
    a model. The drop selector uses the highest eligible level box for
    each model. Explicit distance checks cover the mocap
    payload against static scenery. Compiled scene tests and a replay of
    the recorded F100 pickup and placement pass.
  - 2026-11-22: wide level floor boxes stay in the private planner for
    moving arm links and the carried object. Frozen chassis contact is
    allowed.
  - 2026-11-22: supported static SDF collision meshes enter the private
    planner as per-collider convex hulls. Direct mobile legs check their
    projected bounds. Compiled tests cover scaled and rotated mesh parts,
    moving-arm contact, payload containment and missing mesh diagnostics.
    Concave decomposition and heightfields remain open.
    [MuJoCo mesh geometry](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-mesh).
  - 2026-11-22: portable SDF import keeps a loose single-link compound as
    one rigid body with every box, sphere and cylinder collider in its
    authored frame. The MuJoCo compiler, PyBullet physics and render clients,
    and an Isaac USD stage fixture preserve mass and geometry. The arm
    executor now snapshots measured collider poses for collision checks
    and stops if a compound moves or loses feedback during a task.
  - 2026-11-27: the URDF Panda can plan a fixed-arm pick/place of the
    **Stepped part** from the explicitly bound pinch post. The full compound
    participates in collision checks and the supported-release check uses
    the measured body pose and all authored colliders. The compiled planner
    rejects a destination too narrow for the foot and detects non-grasp-part
    collisions. The first normal MuJoCo GUI trial stopped on excessive
    lift drift. On 2026-11-28 the NoSlip workcell and revised support check
    completed the full GUI mission with a 99.5 mm lift, 0.8 mm hold drift
    and a stationary, upright part within the destination. Arbitrary mesh
    shapes, additional backends and mobile transport remain.
    [Completed trial](docs/status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-place-2026-11-28.json).
  - 2026-12-03: MuJoCo imports a loose body with authored convex mesh parts
    and explicit model-frame inertia. The arm planner retains mesh geometry
    in the payload and uses the named primitive for finger contact. A
    compiled mesh-foot variant passes the Panda plan through retreat and
    rejects a narrow destination and a foot collision. 2026-12-07: the MJCF
    generator splits a concave loose-body mesh into CoACD convex parts (an
    arch dropped over a post straddles it instead of resting on its hull),
    and the spawner no longer caps loose-body mesh hulls at 4 vertices (a
    payload collided as a tetrahedron). The normal MuJoCo GUI pick and place
    passed 3/3 for a convex octagonal foot and 3/3 for a concave arch foot:
    about 99.6 mm lift, placed within 2.8 mm, upright and stationary
    ([receipt](docs/status/evidence/r57-mesh-payload-2026-12-07/README.md)).
    PyBullet the same day: the shared convex parts, 3/3 and 3/3 within 7.4 mm, after its static world stopped
    keeping a copy of a payload's mesh colliders (the part had rested on its own copy). Isaac the same day: the same
    parts as inline convex-hull USD meshes, 3/3 and 3/3 within 5.5 mm.
    On December 9 and 17 Gazebo Fortress completed one normal GUI placement
    of each part. Converting the collision triangles to STL supplies the
    normals DART requires. The measured lifts were 95.9 and 95.7 mm.
    Both parts settled upright on the destination. Gazebo shutdown still
    needed signal escalation in both trials.
    [Gazebo reports](docs/status/evidence/r57-mesh-payload-2026-12-07/README.md#gazebo-fortress).
  - 2026-11-22: the MuJoCo fixed-arm workcell publishes a calibrated
    overhead RGB-D camera. The existing pick-and-place panel can plan a
    Panda cube grasp from three fresh camera estimates. The normal GUI
    completed the `arm_pick_place_lab` camera-led cube mission in 26.52 s.
    The estimate was 1.1 mm from simulator truth. The arm lifted the cube
    96.2 mm, then released and retreated with the cube on the destination.
    [GUI receipt](docs/status/evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-workcell-rgbd-2026-11-22.json).
  - 2026-12-26: repeated camera-guided grasps with five fixed arms (implemented, experimental, 14/20 rounds passed). `scripts/arm_camera_pick_place_repeat.py` sends the arm Home, plans each grasp from the overhead camera
    and returns the cube to a new random pose, ten times. The arms are the FER with the 2F-85, UMI and 2F-140 grippers,
    the YuMi and the Panda, on all four simulators ([criteria](docs/status/evidence/r57-camera-arms-2026-12-26/README.md); the
    first round stopped on a test-script fault, now fixed and rerun);
  - 2026-12-31: repairs for the Panda and 2F-140 failures (12/12 repeat cases passed). The arm can return Home around the
    placed object (`return_home`, GUI option), the planner tries another grasp when an object cannot be placed with the first,
    and Gazebo's grip friction also works for turning fingers. All placements were within 2.2 mm and 3.9° ([causes and results](docs/status/evidence/r57-arm-repairs-2026-12-31/README.md));
  - 2026-12-31: two more grip repairs. Friction against twisting for the 2F-140 on PyBullet: 2 of 5 repeat tasks passed
    (off-centre part 5/10 to 10/10, box 9/10 to 6/10). Its coupled finger joints give way under load, so the pads lean outward.
    The cause is Bullet's 50 solver iterations: 1000 more than halve the lean in the hand alone. On the arm it did not help:
    box and arch together 10 of 20 instead of 15, so it was not kept
    ([results](docs/status/evidence/r57-pybullet-torsion-2026-12-31/README.md)). Since 2027-01-02 this arm keeps its hand within
    5° of upright while it carries and starts and stops its loaded moves over half a second (implemented, experimental, 16 cases queued;
    [causes and rules](docs/status/evidence/r57-gentle-carry-2027-01-02/README.md)). Twelve more rounds are queued for the
    tasks one hand had not done: the UMI and the 2F-140 with the camera over both tables, the Panda with the arch part
    ([rules](docs/status/evidence/r57-remaining-arm-cells-2027-01-02/README.md)). Box-shaped finger pads for the YuMi on Isaac: 3 of 4 repeat
    tasks passed (off-centre part and arch 8/10 to 10/10, cube 10/10, camera 19/20 as before)
    ([results](docs/status/evidence/r57-yumi-isaac-2026-12-31/README.md));
  - 2026-12-31: the overhead camera misjudges the turn of the 4 cm cube, by up to 4° on MuJoCo and 13° on Isaac.
    That caused the YuMi's failed camera moves. With a better estimate (2027-01-01) all six repeat tasks placed 20 of 20 cubes,
    the YuMi on Isaac with two seeds. On Isaac single headings are still up to 5.7° off ([cause and results](docs/status/evidence/r57-camera-heading-2026-12-31/README.md));
  - 2026-12-31: a softer grip for both Robotiq hands on MuJoCo (experimental, both keep it). The finger motors sat at
    their torque limit and light parts crept up the 2F-85's pads. The 2F-85 passed all four cases and its parts shift at most
    1.3 mm instead of 14.5 mm. The 2F-140 placed the arch 10/10 (before 8/10) but the cube 9/10: one move was refused before
    the arm moved. With that corrected, three repeat cases placed 10/10 each (2027-01-01).
    The arch still slides up to 9 mm in the 2F-140's hand ([results](docs/status/evidence/r57-robotiq-mujoco-grip-2026-12-31/README.md));
  - 2026-12-26: the same four arms besides the Panda accept the stepped, mesh-foot, arch and off-centre parts
    (implemented, experimental, 27/32 rounds passed). Offline plans passed 80 of 80
    ([criteria](docs/status/evidence/r57-compound-arms-2026-12-26/README.md));
  - 2026-12-26: one camera that sees both tables (implemented, experimental, 8/12 rounds passed). On the map
    `arm_pick_place_two_view` the grasps are planned from the camera in both directions. The unchanged estimator accepted
    300 of 300 ray-cast images from this view, at most 3.2 mm off
    ([criteria](docs/status/evidence/r57-place-camera-2026-12-26/README.md));
  - broader compound and mesh payload geometry and additional gripper-specific pipelines;
  - coupled mechanisms beyond gear-coupled fingers: the 2F-85's mimic linkage is
    done (12-24, [receipt](docs/status/evidence/r57-robotiq-pick-place-2026-12-24/README.md)); the 2F-140's passes on MuJoCo and Isaac, with the cube and the off-centre part passing on PyBullet; others are open;
  - Done 2026-11-17: Isaac and Gazebo pick and place for the URDF Panda.
    On Isaac, loose world objects are dynamic bodies that publish on
    `/simulation/free_bodies` (20.2 s, place error 0.0 mm;
    [receipt](docs/status/evidence/r57-isaac-pick-place-2026-11-17/README.md)).
    On Gazebo, `urdf_gazebo_articulation.py` drives the display-hold
    controllers and `gazebo_free_bodies.py` publishes truth (27.8 s and
    30.6 s, place error 0.0 mm). UR5, YuMi and a raised UR10 pass the joint
    screen there; the UR10 lying on the floor does not
    ([receipt](docs/status/evidence/r57-gazebo-urdf-arms-2026-11-17/README.md)).
- **Automatic box tasks (2026-11-14, Codex):** normal Arm page explicitly
  starts 1–5 pick/place cycles through the existing IK/OMPL/actions, measured
  opposing contacts, acknowledged attachments and sustained lift/release
  observations. Manual commands, selection/source changes and Stop interrupt.
  Source-finger bounds add upper pinches while preserving normal link padding.
  One normal GUI Panda/MuJoCo/`mobile_manipulation_lab` run completed two
  cycles and all 38 stages, with sustained unsupported grasp and supported
  release in each cycle. This does not qualify other objects or backends.
  [Guide](docs/tutorials/panda-object-tasks.md) ·
  [Measured receipts and retained failures](docs/status/evidence/manipulation-2026-11-14/README.md).
- **How to do it:**
  1. Start from the Panda MoveIt workflow (`docs/tutorials/panda_arm.md`) and
     the attached-object code from the October 9 checkpoint
     (`docs/status/implementation-2026-10-09.md`).
  2. Extend `grasp_target_controls.py` and `native_object_catalog.py`; preserve
     explicit selection, source binding, measured contacts and scene ACK gates.
     Object poses come from labelled simulator truth until perception exists.
  3. For other backends, reuse the backend's joint-trajectory interface
     (Gazebo ros2_control, PyBullet/Isaac spawner joint commands) behind the same action.
- **Done when:** a GUI pick → place of a named object, with measured object
  pose, on MuJoCo plus one other backend.
- **Validation later:** the remaining eleven arms, repeats, interruption/reset (V6).

### R5.8 — Robot hands and grippers

- **State:** implemented, experimental (done-when met 2026-11-19) · **Priority:** I8 · **Depends on:** R3.6, R5.7
- **Goal:** grippers and dexterous hands grasp and release objects with
  measured contact forces.
- **Have:** the Panda gripper cube grasp; DEX-EE and three coupled-tendon
  hands with closure/spread, finger selection and contact feedback.
  [Hand guide](docs/tutorials/native-hand-controls.md).
- **Force feedback continuation (2026-11-13, Codex):** GUI-requested existing-grasp force regulation adjusts source position targets, retains original PID/transmission/force limits and requested effort fraction, unloads initial over-force and interrupts on contact loss, new/worsening external touch, overload, Stop/loss/deadline. One actual pinned Robotiq component fixture reduced about 12 N to 5.25 N per side for a 5 N request; this is not a GUI/hand-family mission. [Guide](docs/tutorials/native-hand-controls.md#regulate-an-established-grasp) · [receipt](docs/status/hand-force-2026-11-13.md).
- **Remaining implementation:**
  - raw torque and tendon hand adapters: **done 2026-11-20** for the installed source hands
    (Wonik Allegro position servos; Shadow Hand coupled J1 + J2 tendons);
  - arm transport for fixed-mount hand families and additional object workflows: **implemented 2026-12-21** for
    the URDF bench hands (`hand_arm`, `hand_transport`); measured for the Allegro on the FER (PyBullet) and, since
    2026-12-23, the LEAP on the FER and the Shadow on a UR10e (PyBullet and Isaac,
    [round](docs/status/evidence/r58-shadow-arm-transport-2026-12-23/README.md)). The Allegro
    passes on Isaac too, the GUI runs the transport, and the Robotiq 2F-85 ([round](docs/status/evidence/r58-robotiq-arm-transport-2026-12-23/README.md))
    and the UMI gripper ([round](docs/status/evidence/r58-umi-arm-transport-2026-12-23/README.md))
    ride on the FER on both backends, and the DEX-EE ([round](docs/status/evidence/r58-dexee-arm-transport-2026-12-23/README.md)) on the UR10e;
  - hands on other backends: the Robotiq 2F-85 joined the Allegro, LEAP and Shadow on PyBullet and Isaac on
    2026-12-23 ([round](docs/status/evidence/r58-robotiq-urdf-2026-12-23/README.md)), and so did the UMI gripper
    ([round](docs/status/evidence/r58-umi-urdf-2026-12-23/README.md)) and the DEX-EE
    ([round](docs/status/evidence/r58-dexee-urdf-2026-12-23/README.md)): **done** for all six.
- **Source-axis object workflow (2026-11-14, Codex):** Hand page now requests
  bounded UMI vertical lift, measured hold and return before release. Custody
  uses actual finger-relative translation/rotation; supported release requires
  actual support and low velocity for one simulated second. Original source
  motors/rates/preload remain; Stop/watchdog/contact/clock/obstacle guards
  interrupt. Source direction, distal-pad fixture placement, passive-load effort
  guards and bounded mount gravity support are corrected. One pinned UMI
  component lifts 49.0 mm, returns to measured support with 1.52 mm seating
  and releases; 38 hand checks pass. Normal GUI and other family/backend
  missions remain. [Procedure](docs/tutorials/native-hand-controls.md#source-axis-object-transport).
- **GUI hand missions (2026-11-17, Claude):** on MuJoCo, the Robotiq
  2F-85, the Robotiq 2F-85 v4 and UMI each pass grasp → lift 5 cm → 3 s
  hold → return → supported release, judged by measured states.
  - Grasp forces: 11.9, 13.0 and 0.7 N per side.
  - Height held within 0.1 mm.
  - Fixed-mount hands lift relative to a new lab support stage.
  - A pedestal/finger collision that kept the Robotiq from ever closing is
    fixed, and the grasp state is debounced.
  - **DEX-EE does not hold** (the cube tilts out of the fingertip tripod);
    it needs grasp synthesis.
  [Receipt](docs/status/evidence/r58-hands-2026-11-17/README.md).
- **DEX-EE grasp synthesis (2026-11-19, Claude):**
  - `hand_grasp_synthesis.py` chooses a three-finger tripod for the box:
    the thumb against F1+F2 on opposite faces at its mid-plane.
  - Per-finger joint targets come from the executed kinematics, and the
    box is placed for the best force closure.
  - The GUI grasps with the new **Synthesized tripod** pose. Normal GUI
    grasp → lift 5 cm → 3 s hold → return → supported release passes, 2/2
    (about 4–5 N per side).
  - Fixes on the way:
    - the support-stage seating jumped instead of ramping;
    - a returned box held firmly by the fingers lost its stage contact;
    - the pose selector stayed on Curl;
    - the Training tab's 1 s rescan stall tripped the hand heartbeat.
  [Receipt](docs/status/evidence/r58-dexee-synthesis-2026-11-19/README.md).
- **Wonik Allegro hand (2026-11-20, Claude):**
  - New native hand `menagerie_wonik_allegro` (Menagerie right hand, BSD-2): its sixteen
    authored joint position servos, Thumb/Index/Middle/Ring groups, Open, Curl and
    **Synthesized tripod**.
  - The tripod synthesis now serves reviewed hands. Allegro adds capsule tips, a link
    clearance check and press targets on one joint line (d = K⁻¹Jᵀn), so its weak kp 1 servos
    press 2 N along the face normal.
  - The fixture keeps the stage vertical for a hand frame that is not z-up. The Allegro scene
    adds MuJoCo's no-slip pass (soft-friction creep sank the box 7 mm).
  - Normal GUI grasp → lift 5 cm → 3 s hold → return → supported release passes 2/2
    (2.1–2.6 N, 48.5–48.7 mm). The DEX-EE GUI regression passes. Five in-process failures
    are kept.
  [Receipt](docs/status/evidence/r58-allegro-2026-11-20/README.md).
- **Shadow Hand (2026-11-20, Claude):**
  - New native hand `menagerie_shadow_hand` (Menagerie E3M5 right, Apache-2.0): its twenty
    authored servos, with each finger's J0 tendon driving J1 + J2.
  - The synthesis handles the underactuated finger. The tip force must lie along the middle
    phalanx for the tendon joints to balance, so the IK keeps the needed tangential share within
    0.6 of the normal force (friction 1.0). Each press also carries a third of the box weight.
  - Normal GUI grasp → lift → hold → return → supported release passes 2/2 (45.5–46.3 mm). The
    Allegro regression passes.
  [Receipt](docs/status/evidence/r58-shadow-hand-2026-11-20/README.md).
- **Shadow Hand on PyBullet and Isaac (2026-12-21, Claude):**
  - The dex-urdf E3M5 right (Apache-2.0) runs on the shared hand bench as `asset_shadow_bench` (fixture
    `shadow_bench`): 24 source joints, J1 and J2 independent as the URDF has them, the source world link dropped.
  - Grasp: a pre-shape 10 mm outside the 30 mm block, then the first and middle fingertips and the thumb squeeze
    together. Closing the fingers first pushed the block off its post.
  - Grasp → lift 5 cm → 3 s hold → set down → release, judged by truth: PyBullet 3/3 (hold tilt 0.049-0.061 rad,
    release 3.8-4.1 mm), Isaac 0/3 (the block never rose).
  - PyBullet needs 400 solver iterations for the light finger chain.
  - Bullet's massless-frame option no longer gives an empty `world` root a mass; with one, the welded bench hand fell
    freely at spawn.
  - An Isaac grasp remains: the finger servos sag there and the thumb does not load the block.
  [Round](docs/status/evidence/r58-shadow-urdf-2026-12-21/README.md).
- **Shadow Hand on Isaac (2026-12-21, later, Claude):** Isaac 3/3, PyBullet 3/3.
  - The Isaac sag was PhysX not converging on the light finger chain (an in-air probe: no contacts, gravity the only
    load, halved by 64 solver iterations). Isaac articulations now take a declared joint armature
    (`isaac_joint_armature`); the Shadow declares the MuJoCo Menagerie hand's 0.0002 kg m², and every joint holds
    Home within 0.014 rad (was 0.25).
  - With the servos holding, the thumb tip still did not load the block. Isaac declares its own grasp
    (`shadow_bench.grasp_stages`): the thumb tip flexed to 0.05 in the squeeze, screened on Isaac over 1 mm block
    offsets (5/5).
  - Lab cycle on Isaac 3/3 (rise 49.1-49.2 mm, tilt 0.039-0.042 rad, release 2.8-3.0 mm); PyBullet keeps the bench
    grasp, 3/3 (0.055-0.073 rad, 3.5-4.0 mm).
  [Round](docs/status/evidence/r58-shadow-isaac-hold-2026-12-21/README.md).
- **Arm transport (2026-12-21, later, Claude):** PyBullet 3/3, Isaac 0/1.
  - The arm is the Franka FER from franka_description 2.9.0 (Apache-2.0), written from its YAML data
    (`franka_fer`); the robot-assets Panda's licence is unresolved and its inertials and joint 4 limit are older.
  - `hand_arm` mounts a bench hand, prepared as on its bench, under a level 10 mm adapter plate, so the bench grasp
    keeps its pose to the block (`asset_allegro_fer`, `scripts/provision_hand_arm.py`).
  - `hand_transport` plans the arm on ArmScene: approach, descent, lift, clear, carry, lower, raise, home. It plans
    from the measured fingers and block, and searches for a set-down that keeps the hand 3 mm off the place post.
    `scripts/hand_transport_cycle.py` runs it with a bounded steady-state bias on the arm targets.
  - PyBullet: placed 1.1-1.2 mm from target, release 1.8-2.0 mm, transport 0.301 m. Isaac: lift and carry pass in
    development, but the Isaac grasp's middle finger hooks below the block and no set-down onto a post clears it.
  [Round](docs/status/evidence/r58-arm-transport-2026-12-21/README.md).
- **How to do it:** extend `robot_lab_mujoco/native_hand_control.py` and
  `robot_lab_gui/native_hand_controls.py`. Measure grasp stability from
  contact forces (`test_native_hand_object.py` shows the pattern).
- **Done when:** a measured stable grasp, lift, hold and release of a documented
  object for each hand family on at least one backend.
- **Validation later:** all finger templates, repeats, other backends (V6).

### R5.9 — Mobile manipulators

- **State:** partial · **Priority:** I6 · **Depends on:** R5.1, R5.7, R5.8
- **Goal:** a mobile base with an arm drives to an object, picks it up,
  carries it and puts it down, from the GUI.
- **Stretch 3 URDF on PyBullet and Isaac (2026-12-19, Claude):** `asset_hello_stretch3`
  from the pinned official `stretch_urdf` (Clear BSD). The source URDF cannot roll
  (box wheels), drags its base, locks its fingers and does not import into Isaac;
  declared lab changes follow the Hello Robot-provided Menagerie model. Drive and
  the normal-GUI arm check pass on both backends; Nav2 one seed: Isaac passed,
  PyBullet failed goal B by 0.05 m. [Receipt](docs/status/evidence/r59-stretch-urdf-2026-12-19/README.md).
- **Stretch 3 grasp (2026-12-19, Claude):** gripper Open/Close presets and a
  measured jaw curve; Menagerie rubber pads; a fixed-base side-reach pick and
  place on the new `stretch_side_reach` map passed 3/3 on PyBullet and 3/3 on
  Isaac, and once more from the GUI's pick controls on each. Shared planner
  additions are opt-in (planned followers, rest-contact exclusions, route
  clearance, width-targeted close); pacing now respects each joint's rate cap.
  Nav2 seeds 1-3 on nav_obstacle then passed 6/6 (goal B 0.12-0.26 m, limit
  0.30). The mobile fetch in mobile_fetch_lab (dock parallel to each table,
  fold the telescope for the carry, place, withdraw) then passed 3/3 on
  PyBullet and 3/3 on Isaac with both interlock probes, and from the GUI on
  each; opt-in node keys `arm_mount`, `carry_posture`, `dock_yaw_tolerance`,
  `fixed_base_maps`, and a declared per-coupling tolerance. With Nav2
  transit (Navigation mode) the fetch passed 3/3 on PyBullet and 3/3 on
  Isaac in the new `mobile_fetch_lab_walled` (the same tables in a walled
  room; the open lab left AMCL 0.3 m off until 12-24), with `nav2_back_off` 1.0 m and
  Nav2 offered only once its lifecycle manager reports active. On 12-20
  camera object poses (head look pose, three RGB-D frames) passed 3/3 on
  PyBullet and 3/3 on Isaac and once with Nav2 on each (estimate 0.5-2.2 mm
  from truth; placed 1.4-10.2 mm from the plan, since the carried block is
  not re-measured), and the node subscribes to the camera only while
  looking. Also on 12-20 a `held_look` phase measures the carried block with
  the gripper D405 (the new URDF-bridge wrist camera) at the drop table, from
  a grasp 35 mm above the block's centre: Display 3/3 on each, Nav2 1/1 on
  Isaac and 3/3 on PyBullet after a fix for a finger-hidden top edge; placed
  0.4-6.4 mm from the plan ([held look](docs/status/evidence/r59-stretch-held-look-2026-12-20/README.md)).
  On 12-24 the open lab passed too, 3/3 on PyBullet and 3/3 on Isaac, with a
  beam-model AMCL overlay for this robot and map (AMCL within 53 mm)
  ([open lab](docs/status/evidence/r59-stretch-open-nav2-2026-12-24/README.md)). Docking still steers by the simulator's pose.
  On 12-25 the loaded fetch crossed uneven ground (`mobile_fetch_lab_uneven`, 35 mm
  high, 4 degrees) 4/4 on PyBullet and 4/4 on Isaac in Display. TIAGo cannot cross it (0/3)
  and now refuses before the pick
  ([uneven ground](docs/status/evidence/r59-uneven-fetch-2026-12-25/README.md)).
  With Nav2 driving, Stretch 3 passed 3/3 on each after its open-room AMCL settings
  were added for this map, and Nav2's paths are now checked for slope before the base
  moves; Nav2 does not plan around steep ground ([Nav2](docs/status/evidence/r59-uneven-nav2-2026-12-25/README.md)).
  On 12-26 `mobile_fetch_lab_rooms` was added: two rooms joined by a 1.0 m doorway, so
  Nav2 must carry the block through a door. On 12-27 Stretch 3 passed 2/3 on PyBullet and 2/3
  on Isaac; both failures stopped in front of the door, where the local planner scores standing
  still best. TIAGo passed 0/9: the second room was too small for its turn, so the drop table
  now stands 0.4 m further back ([results](docs/status/evidence/r59-rooms-fetch-2026-12-26/README.md)).
  Both robots now follow the path with Regulated Pure Pursuit.
  [December 29 passage trials](docs/status/evidence/r59-loaded-passage-2026-12-29/README.md)
  use separate entry and exit goals, an offset for the actual loaded hull
  and a side-arm clearance search. Loaded turns and crossings still abort.
  Keep both costmap checks and require verified placement and withdrawal.
  [Receipt](docs/status/evidence/r59-stretch-grasp-2026-12-19/README.md#nav2-transit-in-a-walled-lab-33-pybullet-33-isaac-resultsfetch-nav2-walled).
- **Have:** native Stretch / Stretch 3 navigation plus taught articulation
  (`native_mobile_control.py`, `native_mobile_workflow.launch.py`,
  [native controls](docs/tutorials/native-controls.md)), marked "runtime
  validation pending".
- **Object custody extension (2026-11-13, Codex):** existing native Stretch sequencer now accepts explicit grasp/release checkpoints from the GUI. Uses actual free-object contacts, sustained opposing-finger forces, relative translational slip and environmental support; navigation after a grasp checkpoint monitors custody and stops on loss. [Implementation and limits](docs/status/mobile-custody-2026-11-13.md). This is an implemented candidate, not a measured pick/place mission.
- **Payload footprint extension (2026-11-13, Codex):** measured collision-bound union includes the last confirmed payload and its fixed descendants in both costmap footprint topics. Transport waits for matching, fresh footprint publication; stale/invalid payload bounds stop native Drive and cancel active task navigation. This is producer-side implementation; costmap-consumption and physical transport acceptance remain pending.
- **Local object pipeline (2026-11-13, Codex):** normal-GUI pick/place recipe buttons, object-relative/world reaches, coupled source-control IK, bounded private planning/collision worker, contact-gated gripper operations and retraction, retained provisional payload bounds and fresh shape receipts from both Nav2 costmaps. Installed `mobile_manipulation_lab` has two benches, a free 35 g cube and matching occupancy. [Guide](docs/tutorials/native-object-tasks.md). Forty-two focused checks and source FK/scene-attachment/widget checks pass; physical mission acceptance remains partial.
- **Configuration detours (2026-11-13, Codex):** bounded seeded bidirectional search replaces straight-edge-only rejection for reviewed Stretch lift/telescope/wrist channels. Actual source motor-slew sampling, held gripper/base/head, payload collision transform and existing worker/executor limits remain. Fifteen focused checks include a real MuJoCo geometry detour with independent dense contact inspection; no loaded source-robot mission is claimed. [Receipt](docs/status/stretch-search-2026-11-13.md).
- **Orientation reaches (2026-11-14, Codex):** GUI task steps can keep the
  measured first-pad orientation or request a world RPY endpoint. Private
  source FK solves point/rotation residuals; keep mode fixes wrist controls
  and checks the planned/measured orientation envelope. Explicit-pose goals
  also check measured final orientation. [Scope](docs/status/reach-orientation-2026-11-14.md).
- **Alternate IK configurations (2026-11-14, Codex):** measured/midpoint/seeded
  source-control IK candidates share one bounded multi-goal search; duplicate
  and colliding endpoints are excluded. A real synthetic MuJoCo wrist fixture
  selects another configuration when its measured-seed goal collides, with
  independent dense contact inspection. Optional shortening no longer discards
  a found route on inspection-budget expiry. Forty-three focused checks and
  three package builds pass; full loaded source missions remain unqualified.
  [Receipt](docs/status/ik-branches-2026-11-14.md).
- **Directional approaches (2026-11-14, Codex):** GUI pick/place recipes can
  approach from above or either horizontal world axis, with a 3–25 cm distance.
  Place retreat uses the same direction; source-pad orientation stays explicit
  and independent. Editing only builds steps. [Receipt](docs/status/takeover-2026-11-14.md).
- **Have (2026-11-20):** TIAGo manual **Plan pose → Execute plan** in MuJoCo.
  The GUI copies its measured source grasp frame, edits base-frame XYZ and
  optionally sets final orientation. The private planner finds bounded torso/arm
  IK endpoints and checks their joint routes. One 20 mm GUI reach settles
  within 0.15 mm on `nav_empty`.
  [Receipt](docs/status/evidence/tiago-cartesian-2026-11-20/README.md).
- **Remaining implementation:**
  - Done 2026-11-17: fetch with Nav2 transit legs and AMCL in Nav mode;
    the 0.6 m docking moves stay truth-steered (AMCL error 0.07–0.13 m).
    Transit only on MuJoCo 2/2 (265 s, 262 s), PyBullet 1/1 (117.5 s).
    [Receipt](docs/status/evidence/r59-tiago-nav2-fetch-2026-11-17/README.md);
  - 2026-11-20: the fetch waits for the owned Nav2 action's terminal result
    and a measured base stop before docking. Stop during action admission
    drains a late acceptance. Normal handoff was measured again in December.
  - Early Isaac trials passed drive and interlock checks, but the TIAGo grasp failed
    (2026-11-17: the block tips at the pre-grasp, or the descent stalls).
    [Receipt](docs/status/evidence/r57-isaac-pick-place-2026-11-17/README.md).
    2026-11-18: true link poses showed a sideways approach at block height
    (the high vias were out of reach). The planner now keeps 15 mm from the
    object on transit legs and always comes in over the top. The block no
    longer tips, but while squeezing, the hand drifts 1.8 cm along the
    closing axis.
    [Receipt](docs/status/evidence/r59-isaac-tiago-approach-2026-11-18/README.md).
    2026-11-20: opt-in compliant PhysX jaw coupling and paired commands are
    implemented. Isaac 6.0.1 schema and source-limit checks passed.
  - **2026-12-19** [TIAGo camera-guided block deliveries](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries)
    passed the full withdrawal check. Navigation took 162.64 s on MuJoCo,
    163.14 s on PyBullet and 241.56 s on Isaac. Both costmaps reported
    the loaded outline before Nav2 transit. Final docking used direct
    control. Isaac also completed direct Display in 209.02 s.
  - **2026-12-18** The [Isaac trace audit](docs/status/evidence/v6-tiago-park-2026-12-17/README.md)
    found that all three December 17 releases tipped after arm retreat.
    The GUI lift measured 99.3 mm. The independent interlocks passed.
    The controller now checks motion through base withdrawal.
  - Done 2026-11-18 (implemented, experimental): **the fetch's grasp
    planned from TIAGo's head camera** (`"pose_source": "rgbd"`; GUI
    **Object pose → RGB-D camera**). A look phase tilts the head; three
    agreeing `rgbd_boxes.estimate_box` fits of the world's declared box
    give the object pose; the place uses the grasp-time offset carried by
    the measured arm. Truth still picks the table and judges. Early camera fits on
    MuJoCo (estimate error 1.5 mm, 167.7 s) and PyBullet (5.1 mm, 142.5 s,
    after its camera mirror learned to draw loose objects and SDF colours).
    [Receipt](docs/status/evidence/r59-tiago-rgbd-fetch-2026-11-18/README.md);
  - 2026-11-21: declared upright-cylinder RGB-D lid fitting and a TIAGo
    fetch map variant are implemented. Projected-image tests cover center
    estimation and partial lid rejection.
  - **2026-12-19** [TIAGo cylinder deliveries](docs/status/evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder)
    reached the final base stop with an upright can in Display on MuJoCo
    (119.88 s), PyBullet (128.93 s) and Isaac (214.14 s). Navigation
    with loaded Nav2 transit and direct docking passed on MuJoCo (168.90 s),
    PyBullet (164.98 s) and Isaac (237.94 s). Repeatability across maps
    and docking without simulator pose feedback remain open.
  - 2026-11-21: the native Stretch task builder and MuJoCo executor now
    also accept declared upright-cylinder camera targets. The installed
    Mobile manipulation lab variant retains the two benches and occupancy
    grid. The compiled collision shape and dimensions must match the estimate.
    Source-camera pickup, transport and supported release remain unmeasured.
  - 2026-11-22: the native Stretch task builder lists level box supports
    from the running scene. A place recipe uses the held object's measured
    collision bounds and pad midpoint, validates fit and requires stable
    contact with the named support before retreat. World XYZ remains an
    operator option. A complete native mission is still pending.
  - 2026-11-28: the original Stretch carried the cylinder 1.13 m through
    Nav2 with both costmap acknowledgements. Physical arrival error was
    0.098 m and 0.029 rad. Use the new named-support offsets and telescope
    alignment to address the unreachable bench center after Nav2 settles.
    [Transit receipt](docs/status/evidence/r59-stretch-camera-2026-11-27/gui-loaded-nav-baseframe-2026-11-28.json).
  - general recognition/pose for unconfigured, other shapes or occluded objects,
    source-specific grasp strategies and further
    source-specific object pipelines;
  - 2026-11-21: the URDF fetch executor checks direct approaches, docking
    corrections and retreats against the projected footprints of authored
    static boxes, spheres and cylinders. Nav2 still owns the long transit.
    Source regressions cover a wall, a docking post and a blocked retreat.
    Static convex mesh hulls now contribute projected clearance.
  - 2026-12-03: direct URDF fetch moves check the swept chassis against
    raster grades and the edge of the heightfield before movement and while
    correcting the measured pose. Profiles default to level terrain patches.
    Nav2 owns long transit. Loaded terrain missions need live qualification.
  - generalize the existing native interlock and measured footprint-consumption gate to other mobile-manipulator adapters.
    2026-11-20: TIAGo fetch requires both costmaps to echo the loaded shape
    before Nav2 dispatch and retains the enlarged footprint through docking
    or Stop until supported release. The outline projects source collision
    bounds at measured joint positions and the measured payload pose.
    Live end-to-end loaded receipt repetition remains open.
  - Broaden TIAGo task planning, grasp/custody, dynamic footprint and map
    workflows beyond the measured fetch variants. Add other-backend pose/joint
    planners; its separate Fortress port remains unavailable. Further
    Fetch/PR2 sources are optional.
- **TIAGo fetch (2026-11-17, Claude), corrected December 18.** One GUI request
  drives TIAGo to `pickup_table`, picks a 150 mm block, carries it about
  2.3 m and places it on `drop_table` (`mobile_fetch_lab`).
  - Each arm phase is planned on arrival from the measured base pose;
    stages are judged by simulator truth.
  - The receipt has a 2 Hz base/object/finger stability trace.
  - The earlier GUI runs reached arm retreat on MuJoCo (108.9 s GUI,
    5.5 mm carry drift) and PyBullet (104.6 s GUI, 17.1 mm).
    [Fourteen historical traces](docs/status/evidence/v6-tiago-park-2026-12-17/historical-audit.json)
    show a tipped block during chassis withdrawal. These runs no longer
    count as stable deliveries.
  - Base and arm never move together: the node and the articulation
    contract both enforce it, and an outside probe confirms it (base moved
    0.2 mm under drive commands during arm motion; an arm target during the
    carry was rejected).
  - New articulation `grip_joints` keep a bounded squeeze across Stop and
    while the base drives.
  [Guide](docs/tutorials/urdf-arm-pick-place.md#fetch-with-tiago-mobile-manipulation) ·
  [receipt](docs/status/evidence/r59-tiago-fetch-2026-11-17/README.md).
- **TIAGo joint routes (2026-11-14, Codex):** normal GUI **Plan targets /
  Plan Home → Execute plan**, private compiled collision snapshots, existing
  bounded RRT-Connect, source-rate servo execution, scene/start/plant/lease
  binding and live contact/tracking/Stop guards implemented for MuJoCo.
  A normal GUI head/torso/arm/finger route completes; another run interrupts
  its second route with actual GUI Stop. A separate fixture demonstrates a
  detour with independent dense contact inspection. One hundred final checks
  pass and three packages build. This is joint-target planning, not Cartesian
  IK, object transport, all-map or other-backend qualification.
  [Guide](docs/tutorials/tiago.md#plan-joint-targets-in-mujoco) ·
  [receipt](docs/status/evidence/tiago-joint-planning-2026-11-14/README.md).
- **Second source (2026-11-14, Codex):** complete official Apache-2.0 PAL
  TIAGo PMB2/arm/pal-gripper source installed with five immutable dependencies,
  original URDF mechanics and twelve independent bounded position channels.
  Existing normal GUI Drive/Mobile arm selection, grouping and command autofill
  work. Head/torso/arm/finger targets, forward and Stop are measured in
  MuJoCo (0.297 m), PyBullet (0.449 m) and Isaac (0.377 m). Isaac ports native
  gravity/root-force layout, source caster contact and wheel-loss units;
  head cameras follow moving carriers, including fixed-link fusion handling.
  Source degenerate inertias/import regularization and uncalibrated velocity
  tracking are declared. Display adapter is separate from completed object or
  SLAM/navigation support. [Guide](docs/tutorials/tiago.md) and
  [receipt](docs/status/evidence/tiago-2026-11-14/README.md).
- **Camera-marker targets (2026-11-14, Codex):** RGB/CameraInfo/image-time TF
  feed bounded ArUco/IPPE object poses to the existing source/scene/plant-bound
  task builder. GUI recipes explicitly select simulator geometry or camera
  fiducials for unheld reaches; missing/stale estimates never fall back to
  truth. Actual rendered marker fixture error is 2.523 mm; this is separate
  from a full robot grasp mission. [Receipt](docs/status/camera-object-targets-2026-11-14.md).
- **Unmarked RGB-D box targets (2026-11-14, Codex):** known-size upright
  color boxes now have aligned depth/calibration/image-time TF estimates,
  separate method caches, source/scene/plant/geometry gates and explicit GUI
  recipe selection. The installed unmarked fixture shares the existing map
  family and autofills a native Stretch command. Actual observer-camera
  MuJoCo render error is 0.494 mm; ROS/Tk/source checks pass. Native-camera
  transport is also observed: four native Stretch frames detect the
  cube after head-only source commands. The startup base interlock remains.
  Full pick/transport missions and general object recognition remain separate.
  [Guide](docs/tutorials/rgbd-object-targets.md) ·
  [Receipt](docs/status/evidence/unmarked-rgbd-2026-11-14/README.md).
- **How to do it:**
  1. Extend the existing `native_mobile_tasks.py` sequencer and
     `mobile_task_controls.py` task builder. Preserve independent Nav2 outcomes,
     source/scene binding, measured custody and costmap receipts; do not create
     a second conflicting base/arm owner.
  2. Reuse R11's articulation contract (`robot_lab_utils/urdf_articulation`)
     for the base inhibit.
  3. Add a "Fetch object" panel: choose object and destination, Start, Stop.
  4. For a second robot, check maintained ROS 2 descriptions (Fetch,
     TIAGo by PAL Robotics), with licenses (see R14.1). PAL's
     [official Humble dependency manifest](https://github.com/pal-robotics/tiago_tutorials/blob/humble-devel/tiago_public.repos)
     and [Apache-2.0 description](https://github.com/pal-robotics/tiago_robot/tree/humble-devel)
     provide an upstream starting point; pin exact revisions before provisioning.
     The existing robot-assets Fetch remains Display-only: its derivative
     `base_link` inertia has zero X/Y diagonals and wheel collisions are
     spheres. Do not promote it by copying a drive profile or inventing
     inertias; use reviewed complete upstream source as a separate variant.
- **Done when:** one measured mission with object pose and stability
  traces; base and arm commands cannot interfere.
- **Validation later:** reset, cancel, watchdog and obstacles per backend and map (V6).

### R5.10 — PX4 flight in all installed worlds

- **State:** partial · **Priority:** validation V5 (code exists)
- **Goal:** the X500 flies in every installed world, with correct spawn,
  takeoff clearance and landing.
- **Have:**
  - All worlds selectable; takeoff-clearance check gate; seven-button Drone controls.
  - `nav_empty`, `nav_obstacle` and `aerial_course` manual flights pass.
  - Mapped and live-depth obstacle route planning (`aerial_obstacles.py`,
    [mapped drone planning](docs/tutorials/mapped-drone-planning.md)).
  - Terrain Heightfield has an X500 launch site at the top of a level
    1.6 m Gazebo platform. The selected-world clearance checker reads
    the same prepared SDF. At the 1.72 m pad the static check clears a
    3 m ascent. The normal GUI passed the flight screen on November 27
    with a 2.916 m climb, all direction and altitude controls, command-loss
    hold and supported landing.
    [Flight receipt](docs/status/evidence/v5-px4-worlds-2026-11-21/terrain-heightfield-gui-2026-11-27.json).
  - The Iris on MuJoCo, 2027-01-02: 24 of 28 worlds passed; the causes of the four failures are repaired, and the new
    flights are queued ([results](docs/status/evidence/v5-iris-mujoco-worlds-2027-01-02/README.md#results)).
- **Remaining implementation:** world-specific fixes found during validation.
- **Done when:** each world: display, takeoff, hold, manual XYZ, land/disarm and
  reset artifacts; actor/plugin failures reported.

### R5.11 — Drone moving obstacles and other drone backends

- **State:** implemented (2026-11-13), experimental · **Priority:** I5 · **Owner:** claude · **Depends on:** R5.10
- **Goal:** the drone avoids moving obstacles and handles sensor loss in flight.
  Drones also fly in a second simulator.
- **Have:**
  - `robot_lab_utils/aerial_tracking.py`: depth clusters → constant-velocity
    Kalman tracks; coasting for 4 s out of view; predicted swept columns; time
    conflicts along the route; a swept memory of where people walked; a 2 m
    standing-height prior.
  - `aerial_obstacles.py`: the floor is estimated from the depth itself; static
    world filter; people's ghost trails are dropped from the RTAB-Map layer.
  - `px4_planning.py`:
    - automatic replanning after holds;
    - walkways: hold at the edge, look ±75°, time the crossing, then cross
      above the swept columns, capped where the camera still sees ground;
    - evasive climb;
    - sensor loss: 1 s grace, hold, land after 10 s, replan on recovery.
  - `px4_ros_controller.py`: takeoff waits for a steady resting heading
    (≤ 0.25°/s) and height; otherwise the runtime restarts PX4's `ekf2` (at
    most 3 times).
  - Test world `aerial_moving` with two walking actors.
  - `scripts/qualify_drone_moving.py`.
  - Second backend: `px4_mujoco_plant.py` (PX4 SITL with a MuJoCo quadrotor
    plant over the simulator interface, HIL lockstep, Iris parameters) as
    robot `px4_iris` on MuJoCo; the same plant with PyBullet physics
    (`px4_pybullet_plant.py`, 2026-12-07) and with Isaac Sim physics
    (`px4_isaac_plant.py` and `robot_lab_isaac/px4_isaac_server.py`,
    2026-12-08), each measured 11/11 on the course and terrain flights.
  - Tutorial: [mapped-drone-planning](docs/tutorials/mapped-drone-planning.md#moving-obstacles-and-sensor-loss).
  - Measured: runs 32 and 34 passed: goal reached; walkers no closer than
    1.08 m; walkway holds and replans; camera loss → hold 1.7 s → land 12 s.
    Run 33 failed before the mission on an estimator fault, which the takeoff
    gate now refuses. PX4 with the MuJoCo plant took off, flew a
    checked 5 m route and landed.
    [Evidence](docs/status/evidence/drone-moving-2026-11-13/README.md).
- **Remaining implementation:** none for this item.
- **Done when:** met: moving obstacles crossed the route, and the drone held,
  replanned or overflew without contact.
- **Validation later (V5):**
  - repeats and statistics;
  - people who react or turn (measured 2026-12-08, 3/3 in
    `aerial_moving_reactive`); a car and a crowd (measured 2026-12-08, 3/3 in
    `aerial_moving_traffic`, with large rigid clusters tracked as vehicles and
    walkway lines extended past where tracks were seen);
  - other worlds;
  - moving obstacles in the MuJoCo plant;
  - the SITL height-estimate noise (0.05–1.7 m at rest on this host).

### R6.1 — Map geometry, alignment and resets

- **State:** partial · **Priority:** validation V2
- **Goal:** runtime coordinates match the maps; resets restore the full state.
- **Have:** real occupancy exports for 17 grids; named reset/contact screens.
- **Done when:** geometry, spawn/goal clearance and resets are verified per
  world and backend, with seeds recorded.

### R6.2 — Dynamic and sensor-disturbance cases

- **State:** implemented, experimental (relay unit-tested) · **Priority:** I16 · **Depends on:** R6.1, R4.2
- **Goal:** seeded moving obstacles and sensor faults: noise, bias, drift,
  delay, dropout, occlusion and outliers.
- **Have:** `src/robot_lab_maps/tools/r6_dynamic_sensor_disturbance.py`
  (framework and tests).
- **Done 2026-11-14 (implemented, unit-tested):** `sensor_fault_relay.py`, a
  seeded relay for LaserScan/Imu/Odometry/Image with noise, bias, drift,
  delay, dropout, occlusion and outliers in time windows, digest traces, and
  truth topics refused; Gazebo launches take `sensor_faults:=<scenario>`
  (the bridge publishes `<topic>_clean`). [Guide](docs/tutorials/sensor-faults.md).
- **Done 2026-11-14 (later):** MuJoCo, PyBullet and Isaac take
  `sensor_faults:=` too; their own sensor publishers are remapped onto the
  relay inputs. The relay script was never installed, so `sensor_faults:=`
  failed at launch until now. Smoke runs on Gazebo and MuJoCo showed the
  +0.5 m scan bias on `/scan`, with `/scan_clean` from the simulator
  ([evidence](docs/status/evidence/r7-simulator-seed-2026-11-14/README.md)).
- **Done 2026-11-15 (implemented, experimental):** actors with real
  collision. `actor_collisions:=true` adds a moving collider per scripted
  actor (`robot_lab::ActorColliders`, pose computed as Gazebo animates the
  skin). A walking person pushed a free box 3.41 m; without colliders it
  passed through
  ([evidence](docs/status/evidence/r62-actor-colliders-2026-11-15/README.md)).
- **Done 2026-12-06 (implemented, experimental):** actors on every backend.
  `robot_lab_utils/actor_motion.py` gives a waypoint actor's pose as Gazebo
  computes it (matched to ignition-common4 to 4 µm); MuJoCo (mocap), PyBullet
  and Isaac (kinematic bodies) move a stand-in that their sensors see, and
  `actor_collisions:=true` lets it push the robot there too. `nav_dynamic`
  now has three walking people; Bumperbot passed 12/12 with goals across
  their paths on four backends, and a walker shoves a parked robot on all
  four with the flag (0.46 m Gazebo, 1.2–1.5 m elsewhere)
  ([evidence](docs/status/evidence/v2-actor-maps-2026-12-06/README.md)).
- **Remaining implementation:** none known. Matching contact magnitudes across backends is validation (V9).
- **How to do it:** a `sensor_fault_relay` node in `robot_lab_utils/`,
  configured per scenario in `scenarios.yaml`, with its own seeds. Truth topics
  are never touched.
- **Done when:** fault traces repeat from seeds; baseline and degraded runs
  share the same task and budgets.
- **Validation later:** recovery-time measurements (V9).

### R6.3 / R6.4 — 3D terrain, aerial volumes and diverse maps

- **State:** partial · **Priority:** validation V9 (code exists)
- **Goal:** height/voxel/mesh queries for legged and aerial tasks; at least six
  distinct seeded layouts across ground, legged and aerial use.
- **Have:** terrain arenas (`gen_terrain_arenas.py`, `gen_heightfield_arena.py`), 54 world profiles.
- **Done when:** class-appropriate terrain/flight missions pass, with
  dimension and frame metadata on maps and results.

### R6.5 — World-to-occupancy generation

- **State:** implemented · **Priority:** I16 · **Depends on:** R6.1, R3.4
- **Goal:** generate a correct 2D grid from any selected 3D world in the GUI.
- **Have:**
  - Worlds tab Generate/Stop with editable seeds.
  - `src/robot_lab_maps/tools/generate_occupancy_map.py`,
    `scripts/review_occupancy_maps.py` and `scripts/refresh_installed_occupancy_maps.py`.
  - Rotated triangle exports.
- **Done 2026-11-14:** free-region labelling from the complete collision mask
  (`--regions seed|all`, `<world>.regions.json`; on `nav_maze` the seed region
  matched the plugin flood fill exactly and `all` added the 235 m² enclosed
  interior), and an explicit **Register reviewed grid…** step
  (`map_registration.py`) that refuses changed files, a changed world or a
  spawn outside free space.
- **Remaining implementation:** none for the two items; worlds with unresolved
  external models: **done 2026-11-20** for `small_house` (AWS furniture resolved from the installed dataset; its grid agrees
  with `dataset_small_house`, occupied IoU 0.846) ([receipt](docs/status/evidence/r65-small-house-occupancy-2026-11-20/README.md)).
- **Done when:** primitive, rotated and furnished mesh worlds produce grids
  that agree with the geometry, and Nav2 uses them.

### R6.6 — External world library

- **State:** implemented (2026-11-17), experimental; missions per world class are V9 · **Priority:** I16 · **Depends on:** R3.6, R6.5
- **Goal:** the requested external worlds (mlherd, Gazebo examples, licensed
  Fuel worlds) are installed with license and status.
- **Have:**
  - 14 dataset worlds and three Gazebo examples installed; all 100 Fortress
    example SDFs downloaded.
  - Hospital fixtures repaired in derived variants; `scripts/integrate_external_worlds.py`.
- **Done 2026-11-15 (implemented, experimental):**
  - **Fixture review:** `scripts/review_gazebo_examples.py` classified all
    100 example SDFs from their content, including the Fuel models they
    include (33 robot, 23 sensor, 16 plugin, 4 actor demos, 23 scenes, one
    empty file). 95 of 99 load headless.
  - **Fuel licences:** `scripts/fuel_models.py` read the licence of every
    Fuel model used (80 models, all CC0 or CC-BY 4.0).
  - **Installed:** the scenes that load and are licence-clear. 19 of 20 are
    now installed with occupancy grids, including the Fuel `heightmap`,
    `import_mesh` and `lightmap` (34 installed worlds).
    `sdf_world.fuel_cache_path` resolves Fuel URIs from Gazebo's cache
    ([evidence](docs/status/evidence/r66-fixture-review-2026-11-15/README.md)).
- **Polylines (2026-11-17, Claude):** `sdf_world` now reads `<polyline>`
  geometry. Each outline is triangulated (ear clipping; simple polygons
  without holes) and extruded into convex triangle prisms, written as
  cached binary STL (`robot_lab_utils/sdf_polyline.py`). Every backend and
  the occupancy generator load them as ordinary meshes, and MuJoCo's convex
  hulls stay exact. Unit-tested. Installing the Gazebo `polylines` example
  world and running a mission on it is the next step.
- **Remaining implementation:**
  - the occupancy generator slices any elevation (`--height`). CELISCA
    floors use separate worlds. Fleet Facility has two floors in one SDF
    and uses a registered occupancy layer for each floor;
  - the robot/sensor demos stay fixtures by design.
- **Polylines world installed (2026-11-17):** `gazebo_example_polylines` is installed with 16 prism
  shapes, MJCF and an occupancy grid (now 20 of 20 example scenes). Its polyline models are
  authored 5 m up and fall in the Gazebo demo. The static snapshot keeps the authored poses, so the
  0.3 m slice is free floor, as for the other falling-object demos. Robot missions in the new world
  classes are V9.
- **Packaged MuJoCo worlds (2026-11-22):** Fleet Ward, Swarm Arena, Marine
  Open Water and Textured Marine Tank now resolve through the regular map
  launcher. Fleet Facility matches the current SDF snapshot, and both
  marine tanks load their wall texture from the package. Terrain Heightfield
  uses a relative raster path. All seven worlds resolved and compiled.
  Fleet infrastructure and mission acceptance remain backend-specific.
- **Done when:** every requested source shows its status, and each new world
  class has one robot mission and a generated occupancy file.

### R6.7 — Terrain generation GUI and four-backend conversion

- **State:** implemented (2026-11-13), experimental · **Priority:** I4 · **Owner:** claude (sole active agent, 2026-11-13) · **Depends on:** R6.3, R6.6
- **Goal:** a GUI page that generates terrain from a provider or
  procedurally, saves it on the SSD with attribution, and converts it for all
  four simulators.
- **Have:**
  - Shared heightfield conversion (`robot_lab_utils/heightfield.py`, `sdf_world.py`), measured Gazebo conventions.
  - `robot_lab_utils/terrain_generator.py`: procedural (seeded spectral) or imported elevation raster
    (GeoTIFF/.npy/PNG with required attribution and license) → SDF heightmap world, MuJoCo hfield
    scene, slope/step occupancy grid, preview and a manifest (inputs, provider, datum, metres/pixel,
    elevation range, file hashes) under `$ROBOT_LAB_RUNTIME_ROOT/terrain/<id>/`; byte-identical
    `regenerate()`; registry merged into the installed maps.
  - **Worlds & mapping → Terrain** page (`robot_lab_gui/terrain_controls.py`): generate, preview,
    use in Launch, Preview 3D, reload settings, check regeneration, remove.
  - Measured: support height through the real launch on Gazebo, MuJoCo, PyBullet and **Isaac**,
    24 points on two terrains within 2.1 mm ([evidence](docs/status/evidence/terrain-generation-2026-11-13/README.md)).
  - Gazebo Fortress heightmap visuals crash its renderer on the Jetson when a camera draws them;
    generated worlds, `terrain_heightfield` and `gait_low_relief` now draw a mesh visual of the same grid.
- **Remaining implementation:** none. Optional: a token-gated web tile provider (keep tokens out of the repo and logs).
- **Done when:** met — generated terrain regenerates identically from its saved inputs and gives
  matching support heights on four backends.
- **Measured 2026-12-07:** driving on `generated_hills`: Ackermann car 16/16 on four backends,
  `lab_tracked` 11/12 on three; Bumperbot and Labbot stall on their casters, differently per backend
  ([round](docs/status/evidence/v9-terrain-drive-2026-12-07/README.md)).
  Walking: A1, Go2 and G1 23/24 lines after the launch learned the terrain's spawn ground height
  (`spawn_ground_z`); before it, legged robots started with their feet in the pad
  ([round](docs/status/evidence/v9-terrain-walk-2026-12-07/README.md)).
  Flight: direct lines 8/8 and routes over a ridge 7/8 on Gazebo and MuJoCo after the aerial
  planner measured heightmaps on their own grid
  ([round](docs/status/evidence/v9-terrain-flight-2026-12-07/README.md)).
- **Validation later:** imported-raster projections and vertical datums.

### R6.8 — Real-world area import from a globe

- **State:** implemented (2026-11-13), experimental · **Priority:** I4b · **Owner:** claude · **Depends on:** R6.7
- **Goal:** open a globe, select an area, and import it as a 3D world for all four simulators with
  elevation, buildings, vegetation, roads and other features; for a city, optionally people and traffic.
- **Survey first (user principle):** gazebo_terrain_generator (BSD-3, needs a Mapbox token, Gazebo only, no
  roads/trees), OSM2World, blosm, gazebo_osm and SUMO were reviewed; the token-free route reuses CesiumJS
  (globe), Terrain Tiles (AWS Open Data), OpenStreetMap via Overpass and Eclipse SUMO, with R6.7's conversion.
- **Have:** `robot_lab_utils/real_world_import.py` (area ≤ 2 km, local aeqd projection, cached downloads saved
  with the world, buildings extruded from footprints with OSM heights/levels, roads/water visual, trees and
  forests, occupancy blocking buildings/trees/water/slopes, free spawn, manifest with WGS84 box, projection,
  attribution and licenses, offline byte-identical regeneration); `real_world_traffic.py` (SUMO netconvert with
  sidewalks/crossings, random vehicle and pedestrian trips, FCD tracks → Gazebo actors); `real_world_server.py`
  + `web/globe.html` (Cesium globe, place search, rectangle selection, import progress); GUI **Worlds & mapping →
  Real place** (open globe, typed box, result, use in Launch, Preview 3D); CLI. Measured: Rostock centre
  (308 m, 116 buildings, 155 roads, 57 trees) on Gazebo, MuJoCo, PyBullet and Isaac: ground and two roofs
  (20.0 and 27.1 m) within 1.7 cm; the people/traffic world (40 people, 30 vehicles) loads in Gazebo with
  the same support heights and no missing actor meshes (rendering not checked visually)
  ([evidence](docs/status/evidence/real-world-import-2026-11-13/README.md)).
- **Remaining implementation:** none. Optional: satellite texture (Mapbox through gazebo_terrain_generator).
- **Done when:** met.
- **Validation later:** robot missions in imported areas; people/traffic behaviour; projection/datum checks
  against surveyed points.

### R7 — Algorithm breadth

- **State:** partial (I19 implementation done 2026-11-14; V10 planner rounds re-run at one revision 2026-11-22, other categories remain) · **Priority:** V10 · **Depends on:** R7.1
- **Goal:** five distinct, correct methods per category, compared fairly.
- **Have:** real methods run in every category:
  - **Global and local planning:** eight global planners and five local
    planners measured on identical seeded goals.
  - **Control:** six path-tracking controllers, measured on a model plant and in Gazebo.
  - **Fusion, perception, localization, state estimation:** measured offline
    with known truth and on recorded or live simulator data.

  Tutorials: [global](docs/tutorials/global_planning_comparison.md),
  [local](docs/tutorials/local_planning_comparison.md),
  [control](docs/tutorials/control_comparison.md),
  [fusion](docs/tutorials/sensor_fusion_comparison.md),
  [perception](docs/tutorials/perception_comparison.md),
  [localization](docs/tutorials/localization_comparison.md),
  [state estimation](docs/tutorials/state_estimation_comparison.md).
- **Target methods** (choose a justified replacement where needed):

  | Task | Five methods |
  |---|---|
  | R7.2 Perception | scan clustering, Euclidean cloud clustering, DBSCAN, RANSAC ground + segmentation, voxel occupancy (+ RGB-D vision stratum) |
  | R7.3 Localization | wheel dead reckoning, AMCL, ICP, NDT, RTAB-Map RGB-D |
  | R7.4 State estimation | KF, EKF, UKF, particle filter, error-state/invariant EKF |
  | R7.5 Sensor fusion | complementary, Mahony, Madgwick, wheel/IMU EKF, wheel/IMU/GNSS UKF |
  | R7.6 Global planning | Dijkstra, A*, PRM, RRT, RRT* |
  | R7.7 Local planning | DWB/DWA, Regulated Pure Pursuit, TEB or replacement, MPPI, Follow-the-Gap |
  | R7.8 Control | PID with anti-windup, LQR, linear MPC, nonlinear MPC, feedback linearization/backstepping |

- **Done 2026-11-14 (implemented, experimental):**
  - **Simulator seeds:** `sim_seed:=<n>` adds a Gazebo world system that
    seeds the shared noise generator. In a measured IMU world, the same seed
    repeated 300 of 300 noisy samples; another seed or no seed matched 0.
    MuJoCo, PyBullet and Isaac publish exact sensors. Their seeded noise is
    the sensor-fault relay, which now runs on every backend
    ([evidence](docs/status/evidence/r7-simulator-seed-2026-11-14/README.md)).
  - **Method records:** `scripts/algorithm_method_records.py` writes one
    ledger record per method (`R7.method_records`, 78 ids: dispatch target,
    installed, tests, mathematics, name/math state). From reading each
    node's code: 59 consistent, 9 corrected, 8 named mismatches kept with a
    note, 2 relays ([records](docs/status/evidence/r7-method-records-2026-11-14/README.md)).
    - **Corrected:** `laser_scan_to_pointcloud` started the reverse
      conversion; the retired MAVROS stub was still dispatched; the catalog
      named a nonexistent TEB package and costmap layer; NavFn was listed as
      a potential field, and the simple/noisy controllers as PID;
      `a_star_planner` and `pure_pursuit` named code that is not dispatched.
    - **Kept with a note:** `dijkstra_planner` ran the same NavFn as
      `navfn_planner` (its own plugin since 11-20); the two robot_localization ids are one node;
      `imu_complementary_filter` is Madgwick; `ekf_3d_estimator` is a planar
      CTRV EKF; `motion_model_estimator` is an IMM; `pose_graph_estimator` is
      a sliding-window smoother; `pd_motion_planner` is a PD controller.
- **Converter runtime (2026-11-14, Codex):** official Humble scan/cloud binary
  is provisioned on SSD with repository SHA256/version records. A real ROS
  three-ray scan converted to the expected XYZ points within 0.14 µm; this is
  a conversion fixture, not a robot mission. Native MuJoCo fault routing and
  seed-before-sensors world copies have focused launch checks.
  [Receipt](docs/status/takeover-2026-11-14.md).
- **Dijkstra (2026-11-20, implemented, experimental):** `dijkstra_planner`
  now dispatches `robot_lab_planning::DijkstraPlanner` instead of NavFn. It
  is an eight-connected uniform-cost search with cost-weighted steps, and
  it raises `PlannerException` when there is no path. On the R7.6 protocol
  it reached 15/15 goals against NavFn's 15/15, with paired time and path
  ratios of 0.994 and 1.003. Its worst clearance was 0.261 m, against
  NavFn's 0.030 m
  ([evidence](docs/status/evidence/r7-dijkstra-dispatch-2026-11-20/README.md)).
- **Remaining implementation:** none for I19.
- **How to do it:** the algorithm code is in `src/robot_lab_algorithms/`,
  with ROS wrappers in `src/robot_lab_adapter/` and the catalog in
  `robot_lab_registry/config/algorithms.yaml`. Dispatch is in
  `src/robot_lab_bringup/config/algorithm_dispatch.yaml`. For each method,
  add a numerical test, an installed adapter and an experiment.
- **Done when:** each category has five integrated methods with numerical
  tests and measured comparisons in fair input strata.
- **Validation later:** the comparisons themselves (V10).

### R8.1 / R8.3 — Backend matrix and concurrent experiments

- **State:** partial · **Priority:** validation V11 (code exists)
- **Have:** MuJoCo and PyBullet Bumperbot Nav2 jobs pass serially and at
  the same time. Budgets stop only their own job.
  [Concurrency evidence](docs/status/evidence/r83-concurrency-2026-10-15/README.md).
  Since 2026-11-22, Gazebo, MuJoCo and PyBullet jobs also pass three at once
  ([V11 round](docs/status/evidence/v11-concurrency-2026-11-22/README.md)).
- **Done when:** R2 contracts and the mobile experiment pass on each backend,
  and concurrent runs keep isolated clocks, seeds and results under budgets.

### R9.1 — Provenance, licenses and clean-host reproduction

- **State:** partial · **Priority:** I20, then V13
- **Have:** 120/125 dependency licenses resolved; asset attribution checked
  (`scripts/asset_attribution.py`); a clean container builds and runs a MuJoCo mission.
- **Done 2026-11-14:** `scripts/external_source_licenses.py` identifies the
  licenses of every runtime source checkout from its license files: PX4
  v1.16.2 is BSD-3-Clause with 23/25 submodules identified (MAVLink generator
  LGPL-3.0, CycloneDDS EPL-2.0, NuttX Apache-2.0); the R14.1 robots resolve
  except BlueROV2 (no license file; package.xml MIT); **2026-12-09:** BlueROV2's meshes now come from the MIT
  `blue` repository with LICENSE files, geometry-checked identical ([round](docs/status/evidence/v7-bluerov2-2026-12-09/README.md)).
  [Report](docs/status/evidence/r91-external-sources-2026-11-14/README.md).
- **Done 2026-12-26:** the imported robots and worlds without a licence of their
  own are traced to the repositories they were copied from. Husky is resolved
  (BSD-3-Clause), as are ANYmal B, YuMi, EVE R3 and, except one world file each, the
  small house, bookstore and office. Fetch is non-commercial only.
  [Report](docs/status/evidence/r91-model-licences-2026-12-26/README.md).
- **Done 2026-12-31:** the remaining models are traced. The factory's ARIAC models
  (10 were open) and the hospital's `HOSPI` robot are Apache-2.0; two Kinova meshes rest on
  the BSD-2-Clause licence of example-robot-data.
- **Remaining implementation:** none for the model licences. Owner decisions: Fetch (non-commercial), the experiment rooms and dynamic
  world (no licence), Robonaut 2 and Valkyrie (NASA's originals are offline), and
  Ginger and PR2 (BSD tag without a licence file; UR5 and UR10 have a text since April 2025).
- **Done when:** a fresh host reproduces the golden comparison, and provenance is recorded.

### R9.2 / R9.3 — Comparison tutorials and release gate

- **State:** partial · **Priority:** validation V13
- **Have:** seven [measured comparison tutorials](docs/tutorials/README.md#measured-comparisons)
  covering simulator missions, recorded simulator streams and controlled
  offline inputs. The December 26 [support matrix](docs/status/evidence/support-matrix-2026-12-26/README.md)
  has 2,267 evidence records and 686 cells: 659 passed, 6 mixed, 20 failed
  and 1 not tested. It counts every run of a cell's newest round. Since January 1 it also
  holds the repeated arm moves, mobile fetches and walking-gait terrain runs.
- **2026-12-19 (implemented, experimental):** one experiment manifest for
  the GUI queue and `robot-lab-concurrent`, with replay of finished runs, and
  a static check of every documented command at a revision (260/260 at
  `7ae8c978`, 319/319 at `7924005c` on January 1). [Receipt](docs/status/evidence/v13-commands-manifests-2026-12-19/README.md).
- **2026-12-26 (start-up check):** every documented launch (66) and 89
  documented nodes and tools were run; the defects found are fixed.
  [Receipt](docs/status/evidence/v13-documented-launches-2026-12-25/README.md).
- **December 31:** the Go2's failed flat mission on Gazebo is explained by a 0.23 m
  localization error next to a goal. With finer localization settings for this map it passes
  3 of 6 missions on Gazebo (2 of 6 without) and 3 of 3 on MuJoCo, so they stay (January 1).
  Two of the three failures are a "collision ahead" stop just after the start
  ([round](docs/status/evidence/v13-go2-gazebo-flat-2026-12-31/README.md)). Its cause is a
  leftover setting: the robot walks an arc into a block instead of turning first. Turning first
  is now set: 11 of 14 missions pass on Gazebo, MuJoCo and Isaac, 9 before, and none is aborted. The three
  failures, all on Gazebo, miss the second goal by 0.28 to 0.30 m; the limit is 0.25 m
  ([round](docs/status/evidence/v13-go2-turn-first-2027-01-01/README.md#results)). The Go2 now also walks on
  to its closest approach at flat goals: 16 of 17 missions pass, 14 before. One Gazebo goal beside a block still
  fails ([round](docs/status/evidence/v13-go2-flat-goal-stop-2027-01-01/README.md#results)).
- **January 1:** with a small sideways wheel slip (0.001) on Gazebo, Husky turns about its
  centre and passes 6 of 6 missions; without it, 0 of 12
  ([round](docs/status/evidence/v13-failing-cells-2026-12-26/README.md#husky-on-gazebo-turns-about-the-wrong-point)).
- **Remaining:** the 27 cells that do not pass, and the robot, map, backend and
  task combinations without a cell.
- **Done when:** every release claim maps to artifacts; failures and limits
  are published.

### R9.4 — Optional physical Bumperbot HIL

- **State:** blocked: needs the physical robot, a safe setup and explicit
  authorization. Simulation work never authorizes motor or FCU actions.

### R10.1 — Shared-world multi-robot sessions

- **State:** partial · **Priority:** validation V7 (code exists)
- **Have:** namespaced controllers, sensors and TF in one Gazebo world;
  per-instance and group Drive; scoped reset. Two overlapping Nav2 missions
  are measured. [Fleet guide](docs/tutorials/fleet-and-swarm.md).
- **2026-11-20:** The shared-world Fortress server and optional client run as
  separate launch-owned processes. A Linux subprocess check measures exit on
  launcher loss. Multi-member simulator shutdown remains V7.
- **Done when:** contacts, member loss/reset and shutdown are measured for
  3–8 members on each advertised backend.

### R10.2 — Fleet management and Open-RMF

- **State:** implemented, experimental · **Priority:** I9 · **Depends on:** R10.1
- **Goal:** missions are dispatched to a fleet and coordinated at shared
  places (corridors, doors, lifts, chargers).
- **Have:**
  - Humble Open-RMF adapter (`robot_lab_utils/fleet_rmf_adapter.py`) driving real Nav2 missions.
  - Queues, nearest-idle allocation, pause/resume/cancel.
  - Physical door and lift events; one Bumperbot lift ride L0→L1→L0;
    post-exit parking. [Remaining-work guide](docs/REMAINING_WORK_GUIDE.md).
- **Done 2026-11-14 (implemented, experimental):**
  - shared-zone reservations (`fleet_zones.py`): single-lane passages from
    every map, door sweeps, docks and declared zones; a member is held 1 m
    before a zone a peer holds, with its task suspended, not canceled;
  - circular yield waits resolve to the oldest task without cancellation;
  - **Recover held lift** can drive the passenger out and park it;
  - RMF energy accounting from a drivetrain calibration
    (`fleet_energy_calibration.py`), gated per model on description hash and
    ≤ 25 % held-out energy error; modeled SOC sent to RMF;
  - measured: native and RMF two-robot door crossings, Bumperbot/Labbot
    calibrations (6 % / 15 % held-out).
    [Evidence](docs/status/evidence/fleet-zones-energy-2026-11-14/README.md).
- **Done 2026-11-18 (implemented, experimental): doors, chargers and energy
  without a lift.** The infrastructure node takes an optional `lift` (one
  floor `L0` without it; lift commands refused), with the lift footprint and
  door path zones in configuration. New world `fleet_ward`: two rooms, one
  physical sliding door, two chargers. Bumperbot and Labbot cross the door
  at once (the door reservation holds one, closest approach 1.05 m, no
  contact), then dock and charge (0.7988 → 0.8047 modeled fraction in 10 s).
  The energy certificates were re-bound after a system update changed the
  readback library (new readback case passes).
  [Receipt](docs/status/evidence/r102-fleet-ward-2026-11-18/README.md).
- **2026-11-20 (implemented, experimental):** Goals, coverage, and traffic
  recovery use the member's observed floor and matching acknowledged Nav2
  map. Lift transport and RMF preserve floor identities on queued routes.
  The Fleet GUI shows the confirmed navigation floor. Focused checks use
  both authored `fleet_facility` grids. Live mixed-floor missions remain V7.
- **Remaining implementation:** none known; larger fleets and RMF in other
  worlds are validation (V7).
- **How to do it:** extend `fleet_controller.py`, `fleet_transport_queue.py`,
  `fleet_lift_recovery.py` and `fleet_rmf_adapter.py`. Keep reservations and
  observation gates; never move a robot by bypassing them. Batch runs:
  `robot-lab-fleet-workload --spec ...`.
- **Done when:** two-robot conflicts at a shared resource resolve, with
  physical outcomes matching task status. *Met for one door, twice
  (2026-11-14).*
- **Validation later:** larger fleets, three-robot passages, occupied-lift
  drive-out run, contacts, loss (V7).

### R10.3 — Swarm robotics

- **State:** implemented, experimental (air pending) · **Priority:** I10 · **Depends on:** R10.1
- **Goal:** formation, rendezvous, dispersion, flocking and cooperative
  coverage for ground robots and drones, with group Stop and member loss.
- **Have:**
  - Four centralized ground kernels with freshness/separation guards.
  - Two-X500 range-reference formation and operator-loss landing (measured).
  - Formation route Plan/Execute (`aerial_swarm_route.py`, `aerial_swarm_controller.py`).
- **Done 2026-11-14 (implemented, experimental):**
  - per-member behaviours from each robot's own scan, ported from ROS2swarm
    (`swarm_behaviours.py`: dispersion, attraction, aggregation, minimalist
    flocking, protection layer);
  - cooperative coverage measured from scan rays (`swarm_coverage.py`);
  - `loss_policy: replan` for ground swarms, coverage and aerial groups;
  - lidar mounting yaw in scan bearings (Bumperbot lidar is turned 3.14 rad);
  - measured: dispersion 0.94 → 3.15 m; coverage 90 % after a real member
    loss. [Evidence](docs/status/evidence/swarm-distributed-2026-11-14/README.md).
- **Done 2026-11-18 (implemented, experimental): aggregation gathers.**
  Members had frozen against walls (the scan guard stops a forward command
  inside its stopping corridor, short of the protection layer) and against
  peers their lidar cannot see. Behaviours now turn in place short of the
  guard's corridor, and a member held by the separation guard turns away
  from the nearest peer. In a new 5 × 5 m `swarm_arena`, three Bumperbots
  starting 3.6–4.0 m apart gather (mean 3.9 → 1.0 m; all within 1.5 m from
  21.9 s and 56 % of 180 s). Mixed Bumperbot/Labbot groups only partly
  aggregate (a Labbot cannot see a Bumperbot). Attraction gathers in the
  open (2.5 → 0.39 m in about 7 s); in the arena it goes to the walls.
  Flocking does not flock (alignment about chance) and is time-boxed.
  [Receipt](docs/status/evidence/r103-swarm-aggregation-2026-11-18/README.md).
- **Fixed 2027-01-02: air formations of three and four drones.** Slots were
  given out by name, so drones from the automatic spawn grid had to change
  places and the 2 m peer guard held them for good. After a member loss with
  `replan`, the new slots lay inside the no-fly column of the lost drone.
  Slots now follow the order along Y, and the formation moves clear of the
  column. Checked with an offline simulation in the unit tests.
- **Flights of three and four drones, 2027-01-02:** one of three passed
  ([results](docs/status/evidence/v7-aerial-swarm-2027-01-02/README.md#results)).
  A video plugin of PX4 flooded Gazebo's discovery, so the drones got their
  inertial data late. Sessions no longer load it. Six flights with the repair
  are queued; they cover every group mode, the loss of a member and the loss
  of the operator
  ([rules](docs/status/evidence/v7-aerial-swarm-repaired-2027-01-02/README.md)).
- **Remaining implementation:**
  - the −inf lidar sector in RGB-D-off sessions (keep RGB-D on). A probe with
    11 variants of one Bumperbot is queued to find the cause
    ([rules](docs/status/evidence/r103-lidar-sector-2027-01-02/README.md)).
- **How to do it:** compare with ROS2swarm behaviours (see the
  [extension guide](docs/NEXT_EXTENSION_GUIDE.md)). Keep per-FCU IDs, ports,
  leases and frames. Settle on FCU time; watchdogs use wall time.
- **Done when:** measured relative motion and member-loss outcomes for each
  behaviour on ground and air. *Ground dispersion and coverage-with-loss
  measured; aggregation and attraction measured 2026-11-18; ground flocking stays
  together and travels 6.2–6.4 m only with the opt-in `migrate` setting
  ([2026-11-28](docs/status/evidence/v7-swarm-flocking-2026-11-28/README.md)); air pending.*

### R10.4 — Underwater robots and controllers

- **State:** implemented, experimental · **Priority:** I11
- **Have:** the self-made eight-thruster `lab_rov`; the pinned CC-BY MBARI
  Tethys AUV with fins and trim; Fortress buoyancy, drag and added mass.
  Tank surge/depth, reef depth/turn and a gentle tank curve are measured.
  [ROV](docs/tutorials/marine-rov.md), [AUV](docs/tutorials/tethys-auv.md).
- **Done 2026-11-14 (implemented, experimental):** MuJoCo plant for `lab_rov`
  (`marine_mujoco_plant.py`, `simulator:=mujoco`) with ported Fortress buoyancy,
  damping, added mass and thrusters behind the unchanged controller; the same
  probe gives 1.03 vs 1.07 m surge and 1.44 vs 1.50 rad yaw (MuJoCo vs Gazebo).
  Current feedforward from the declared damping: 15 s in 0.1 m/s cross current
  drifts 1 cm (was 0.37 m upstream).
  [Evidence](docs/status/evidence/marine-mujoco-currents-2026-11-14/README.md).
- **Done 2026-11-18 (implemented, experimental): PyBullet plant.** The
  water and thruster wrench is engine-neutral (`WaterForces`);
  `marine_pybullet_plant.py` integrates it in Bullet (`simulator:=pybullet`).
  The same probe gives surge 1.041 m, yaw 1.439 rad, 3.5 cm drift in a
  0.1 m/s current and disarm on operator loss (MuJoCo: 1.030 m, 1.437 rad,
  0.9 cm). The MuJoCo plant's spawn yaw was read in degrees; fixed.
  [Receipt](docs/status/evidence/r104-marine-pybullet-2026-11-18/README.md).
- **Remaining implementation:**
  - BlueROV2 candidate license review (R9.1): done 2026-12-09 ([round](docs/status/evidence/v7-bluerov2-2026-12-09/README.md));
  - Done 2026-11-19 (implemented, experimental): the ROV on Isaac Sim
    (`marine_isaac_plant.py`, PhysX rigid body with the shared water
    forces): surge 1.038 m and yaw 1.452 rad, as on the other three
    backends. [Receipt](docs/status/evidence/r104-marine-isaac-2026-11-19/README.md);
  - Done 2026-11-19 (implemented, experimental): Tethys plants on MuJoCo,
    PyBullet and Isaac (ported buoyancy, hydrodynamics, thruster and fin
    LiftDrag; `auv_simulator.launch.py simulator:=mujoco|pybullet|isaac`).
    Cruise matches Gazebo (2.42–2.43 vs 2.45 m in 10 s); a cruising turn
    reaches 0.86 / 0.51 / 0.49 rad against 1.19 rad. The added-mass Coriolis term is off
    by default (closest to Fortress 6.18 of three forms).
    [Receipt](docs/status/evidence/r104-tethys-mujoco-2026-11-19/README.md);
  - ~~why the ported turn is slower than Gazebo's~~ **identified 2026-11-20:** Fortress 6.18 applies the SDF's positive
    added-mass values with the opposite sign to Fossen, leaving Gazebo's hull with 20 % of its yaw inertia; steady turn
    rates agree and the gap is spin-up. The port stays Fossen-correct
    ([receipt](docs/status/evidence/r104-tethys-turn-identification-2026-11-20/README.md)).
- **Done when:** station keeping, all axes, disturbance and loss measured with body and force evidence.

### R10.5 — Underwater worlds, sensing, SLAM and navigation

- **State:** implemented, experimental (saved-map relocalization pending) · **Priority:** I11 · **Depends on:** R10.4
- **Have:**
  - Five water worlds (tank, reef, harbour, cave, wreck).
  - IMU/RGB-D bridges, labelled ideal pressure, DVL emulation (no native plugin), directional sonar.
  - ROV visual/ICP and AUV geometry registration.
  - RTAB-Map save/reload; curved AUV routes (`auv_routes.py`).
- **Done 2026-11-14 (implemented, experimental, unit-tested):** volumetric AUV
  routes (DP depth profile over/under obstacles within the 0.1 slope) and
  current-aware ranking by travel time through the operator-authored current,
  refusing > 0.5 rad crab.
- **Done 2026-11-19 (implemented, experimental): a mission from the sensor
  estimate.** On Gazebo, Tethys planned and flew a 3.5 m route from the
  IMU/pressure/DVL estimate (RTAB-Map mapping online) and stopped 0.20 m
  from the goal by truth; the estimate stayed within 0.13 m. A 6.5 m route
  diverged after 3 m (vehicle yaw/pitch drift); a start 1.5 m deep was
  refused by the depth clearance. *Done-when met for one mission.*
  [Receipt](docs/status/evidence/r105-auv-estimated-mission-2026-11-19/README.md).
- **Done 2026-11-19 (implemented, experimental):** AUV saved-map
  relocalization.
  - New `marine_tank_textured` world: unique marker panels in the forward
    camera's view, clear of the route.
  - New opt-in `visual_features:=true` (Tethys mapping is otherwise
    geometry-only and stores no visual words).
  - Tethys maps and saves the route, then relocalizes in a fresh launch and
    flies the mission from the saved map: 2/2 runs, 0.18 and 0.31 m from
    the goal.
  [Receipt](docs/status/evidence/r105-auv-relocalization-2026-11-19/README.md).
- **Remaining implementation:**
  - ~~longer AUV routes~~ **done 2026-11-20:** the 6.5 m divergence came from the controller (measured-sideslip
    feedback into the unstable hull, a second integral on depth, a 1 m line-of-sight lookahead), now fixed. In a new
    60 × 40 m `marine_open_water` bay, Tethys flies 20 m (2/2, 0.18 m), a curved 23 m route (0.14 m) and a 43 m
    two-leg mission (0.10 m) from its sensor estimate. The tank routes now end 0.05–0.08 m from the goal
    ([receipt](docs/status/evidence/r105-auv-long-route-2026-11-20/README.md));
  - ~~relocalization in the default geometry-only mode~~ **done 2026-11-20:** geometry-only localization now starts
    at the mapped origin (the estimator shares the spawn) and ICP localizes on 3D structure in view: 2/2 in
    `marine_tank_textured`; the featureless tank still cannot
    ([receipt](docs/status/evidence/r105-auv-geometry-reloc-2026-11-20/README.md)).
- **How to do it:** `marine_sensors.py`, `marine_navigation.py`, `marine_pipeline.py` and
  `map_archive.py` in `robot_lab_utils/`. Never feed simulator pose into the estimator.
- **Done when:** an obstacle or inspection mission runs from real sensors and estimates.

### R10.6 — Six- and eight-legged robots

- **State:** implemented, experimental (recovery unit-tested) · **Priority:** I12
- **Have:**
  - Pinned MIT `hexapod_ros2` (CAD) and the self-made `lab_octopod`.
  - Tripod/tetrapod/ripple/wave gaits; four backend adapters.
  - Low-relief travel and hold pass on all four simulators.
  - [Gait guide](docs/tutorials/multi-leg-gaits.md).
- **Done 2026-11-14 (implemented, experimental, unit-tested):** bounded slip
  and support-loss stance recovery in terrain mode (`gait_recovery.py`).
  Independent estimation is the existing contact-kinematic odometry; the
  open-source octopod is the R14.1 source octopod.
- **Done 2026-11-19 (implemented, experimental):** saved-map Nav2 goals
  for every gait model on MuJoCo `nav_empty`.
  - Each model acquires and saves a map, then reaches a goal on it in a
    fresh launch, judged by independent truth: hexapod 0.09 m, octopod
    0.08 m, centipede 0.12 m.
  - The centipede passed 1 of 2: the other run stopped 0.157 m off,
    outside the 0.15 m contract.
  - `scripts/qualify_gait_saved_map.py`.
  [Receipt](docs/status/evidence/r106-gait-saved-map-2026-11-19/README.md).
- **Slip mission (2026-11-19, recovery not exercised):** new `gait_slip_patch` world (friction-0.05
  plate; MuJoCo contact priority so the plate's friction applies). The octopod crosses it at its
  0.045 m/s limit without a measured slip. Plates rolled 4–6° (enough to beat the friction) exceed the
  gait's 2 cm terrain envelope, and the gait stops before them. The recovery stays unit-tested.
  [Receipt](docs/status/evidence/r106-gait-slip-2026-11-19/README.md).
- **Remaining implementation:**
  - per-model terrain measurements. **Measured, 19 of 24 cases pass by their newest run (December 31):** `terrain_relief_m` in each `gait.yaml`
    sets how far a foot may adapt (hexapod ±7.5 mm, octopod and centipede ±30 mm), and the world `gait_rough_relief`
    has 40 mm relief, which the hexapod must refuse. The first round passed 11 of 24, because it asked the hexapod
    and centipede for up to 3.4 times the turn rate their stride allows. At reachable rates 8 of 13 repeats passed. The
    hexapod and octopod now pass all their cases. Open for the centipede (3 of 8): on some patches of 40 mm
    relief it turns right at just under half the commanded rate, and on PyBullet too few feet carry load when it starts to walk ([results](docs/status/evidence/r106-gait-terrain-2026-12-26/README.md)).
    **Saved-map goals on relief, implemented 2026-12-26, first full round 10 of 20, latest batch 18 of 23 including flat repeats:** `gait_low_relief_room` (8 mm) and
    `gait_rough_relief_room` (40 mm) put the relief in a 6 m walled room with four boxes, because the open relief
    worlds gave the lidar nothing to map. The gait workload turns terrain mode on before Arm
    (`qualify_gait_saved_map.py --terrain`, or the **Gait: adapt measured low relief** box in Experiments)
    MuJoCo passed 5 of 5, Isaac 3 of 5, Gazebo 2 of 5, PyBullet 0 of 5. Isaac's start check, the Gazebo hexapod's map
    heading and the slow final approach are corrected. PyBullet was slow because the floor, relief and walls collided with
    each other; a physics step now takes 0.3 to 1.0 ms instead of 15 to 16 ms, and its five cases were repeated
    ([first results](docs/status/evidence/r106-gait-terrain-nav-2026-12-26/README.md)).
    [December 29 review](docs/status/evidence/repeats-2026-12-29/README.md#terrain-acquisition-and-recovery) found three PyBullet starts with insufficient contact and two interrupted Gazebo centipede routes. The first stationary adjustment repeat passed 2/5 PyBullet pairs. The next batch passed 3/7 PyBullet and Gazebo pairs. The [entry blend](docs/status/evidence/repeats-2026-12-29/entry-jan02.json) still lost support on both PyBullet starts. Check compliant soles on both maps and retain the actual contact guards.
    **Recovery mission done 2026-11-20:** lateral pushes (60–100 N, 0.3 s, MuJoCo
    base force pulse now in `gait_simulator.launch.py`) trip the octopod's support-loss check, and the bounded recovery
    pauses, resumes in 1.3–1.6 s and finishes the walk (4/4 tripped pushes); the slip trigger itself was not reached
    ([receipt](docs/status/evidence/r106-gait-push-2026-11-20/README.md));
  - saved-map goals on other backends, and a passing centipede run in a second world. **2026-11-20, `nav_obstacle`
    (MuJoCo):** hexapod 0.128 m and octopod 0.099/0.105 m pass; the centipede fails on its long footprint and heading
    ([receipt](docs/status/evidence/r106-gait-saved-map-obstacle-2026-11-20/README.md)). **PyBullet:** the octopod
    passes (0.091 m); the hexapod's in-place turn drifts and the centipede maps too slowly
    ([receipt](docs/status/evidence/r106-gait-saved-map-pybullet-2026-11-20/README.md)). **Hexapod turn fixed
    2026-11-20:** the gait turned about the leg centre, 0.163 m from the root frame, so an in-place turn moved the
    robot 0.15 m per radian on every backend. Feet now follow the root frame's twist under one rigid stride scale
    (drift 0.208 → 0.006 m on MuJoCo, 0.220 → 0.011 m on PyBullet). The hexapod now passes on PyBullet (0.125 m),
    and the MuJoCo goals re-pass for all three models (0.098 / 0.083 / 0.110 m). Legs on the centipede's bending
    spine now take their root pose from the spine angles. The centipede passes `nav_obstacle` from the open spawn
    (0.113 m, 0.125 rad), its first second-world pass, in one run. On PyBullet it now maps and passes too (0.083 m),
    so all three models have a PyBullet saved-map pass. Its in-place turn still drifts 0.09 m, from foot slip
    ([receipt](docs/status/evidence/r106-gait-turn-2026-11-20/README.md)). **Gazebo and Isaac (2026-11-20):** on
    Gazebo the octopod (0.069 m) and centipede (0.057 m) pass; the hexapod is 0.157 m off by truth after Nav2
    succeeds. On Isaac the octopod maps, but at about 0.05× real time its goal does not fit the 900 s workload
    limit (0.113 m away and closing). Navigation now uses a stance-polygon footprint instead of a circle about the
    root (the centipede and hexapod then pass `nav_obstacle` from the world's corner spawn) and filters lidar
    returns from the robot's own legs. The qualifier has Isaac/Gazebo run budgets
    ([receipt](docs/status/evidence/r106-gait-backends-2026-11-20/README.md)). **Isaac and Gazebo (2026-12-08):** with Isaac physics at 250 Hz
    (implicit leg PD drives; 0.13–0.18× real time instead of 0.05×) the hexapod, octopod and centipede reach their
    saved-map goals on Isaac 6/6 over two rounds (0.052–0.138 m). On Gazebo the December 6 initial-pose node had
    started AMCL 90° off (the hexapod's odometry starts at −90°); it now applies only the motion since it first saw
    odometry, and the hexapod passes 2/3 (0.061, 0.147 m; in the third AMCL's estimate jumped 1.2 m near the goal); three more runs recording the self-filtered scan passed 3/3 (5/6 in all) and showed no leg return reaches AMCL
    ([receipt](docs/status/evidence/r106-gait-isaac-rate-2026-12-08/README.md)).
- **How to do it:** `gait_model.py`, `gait_controller.py`, `gait_odometry.py` and
  `gait_terrain.py` in `robot_lab_utils/`. Keep one owner of `/gait/state`.
- **Done when:** walking on terrain, contacts and saved-map navigation per model and backend.

### R10.7 — Segmented and additional robot forms

- **State:** implemented, experimental (0.18 m step crossed 2026-11-19) · **Priority:** I12
- **Have:** self-made centipede, snake, catamaran USV; imported Gazebo tracked model and
  articulated-flipper vehicles, and a sprung amphibious rover. Each has native
  controls; mapping, navigation and shore cases are measured.
  [Native forms](docs/status/native-forms-2026-10-30.md).
- **Amphibious rover on Isaac (2026-12-08):** the shared amphibious water forces in the Isaac runtime, wheel
  servos and suspension as implicit PhysX drives with the same gains and caps, no visual-only colliders in water
  worlds, marine route budgets on simulated time; the shore round trip passes 3/3 within 0.10 m (four backends now).
  [Round](docs/status/evidence/r107-amphibious-isaac-2026-12-08/README.md).
- **Isaac flipper step (2026-12-08):** with the pose-difference angular rate
  and the flipper joints' PhysX velocity bound raised from the imported
  0.3 rad/s servo rating to 20 rad/s (the earlier flipper joint-rate term
  removed), the strong-flipper vehicle crosses the 0.18 m step (6/6), climbs
  the five-step flight and goes up and over on Isaac as on MuJoCo.
  [Round](docs/status/evidence/r107-isaac-flipper-step-2026-12-07/README.md).
- **Done 2026-11-14 (implemented, experimental):** flipper-aware terrain
  policy from the robot's own depth camera and IMU (`tracked_flippers.py`,
  GUI **Automatic terrain flippers**). Measured at a 0.18 m step: it
  sequences approach → climb, but neither it nor fixed flippers climb; the
  4 Nm flipper cap is back-driven and the hull rears past the 0.6 rad tilt
  guard. [Evidence](docs/status/evidence/flipper-stairs-2026-11-14/README.md).
- **Done 2026-11-19 (implemented, experimental):** `lab_tracked_strong_flippers`
  (40 Nm flipper PID) with a full-press climb state crosses the 0.18 m step
  (up, along the tread, down) in 2 of 2 runs. Fixed flippers or the default
  climb still fail on the same vehicle.
  [Evidence](docs/status/evidence/flipper-strong-2026-11-19/README.md).
- **2026-11-20:** standalone tracked launches use the same per-run cleanup
  watcher as the normal GUI launch. Fleet launches also tag their nodes for
  cleanup if the launcher exits abruptly.
- **Remaining implementation:**
  - other backends for the forms: **USV done 2026-11-20** (the catamaran's surface controller on the MuJoCo, PyBullet
    and Isaac marine plants, within a few percent of Gazebo;
    [receipt](docs/status/evidence/r107-usv-backends-2026-11-20/README.md)). **Snake on PyBullet 2026-11-20
    (implemented, navigation not passed):** a rolling-contact adapter lets the snake walk and map on PyBullet. Its
    serpenoid speed, 0.33–0.40 m/s whatever the command on both backends, now follows the command (0.074–0.085 m/s
    at 0.08). Saved-map goals still fail: on PyBullet the rolling odometry is interrupted, and on MuJoCo the robot
    stops 0.17–0.22 m short by truth ([receipt](docs/status/evidence/r107-snake-pybullet-2026-11-20/README.md)).
    **2026-12-06 (implemented, experimental; navigation still unreliable):** the MuJoCo shortfall came from AMCL
    starting at the spawn pose after the snake crept 0.03–0.10 m while arming (odometry within 1 %); a new
    `gait_initial_pose.py` starts AMCL at the current pose for every gait robot. Reverse commands no longer jump
    every wave target (a jump threw the snake 0.19 m past a goal), and the snake goal checker is 0.10 m / 0.12 rad.
    Saved-map goals then passed 1/3 (within 0.11 m), forward-only planning also 1/3 (reverted); slow speed
    response near the goal remains ([round](docs/status/evidence/v7-snake-localization-2026-12-06/README.md)).
    **2026-12-07:** a 0.025 m/s RPP approach floor for serpentine robots (was 0.005) took it to 2/3 (0.125–0.138 m);
    the failure shuffled at Reeds–Shepp cusps for 400 s ([round](docs/status/evidence/v7-snake-approach-2026-12-07/README.md)).
    **2026-12-08:** every snake map had been registered 0.28–0.31 rad off, because the virtual drive scan moved
    `angle_min` per scan and slam_toolbox reads a laser's angles from its first scan; the scan now keeps a fixed grid
    and shifts beams. With a measured turning radius (yaw bias 0.07 → 0.14: 2.1–2.4 m → 1.1 m, planner radius 1.2 m)
    the MuJoCo saved-map goal passes 3/3 (0.036–0.070 m, about 55 s); PyBullet now maps, and its rolling odometry holds
    (rejections about 25 % → 1–2 %) after a 0.3 s wheel-support hold, a wheel-load Arm rule, dropping up to two
    free-spinning wheels and pairing each joint sample with its own IMU sample; weighting each wheel by its load then
    raised PyBullet odometry from 48 % to 69 % of the distance driven straight, and the PyBullet saved-map goal passed
    2/2 for the first time (0.142, 0.150 m; MuJoCo 2/2 again)
    ([round](docs/status/evidence/v7-snake-radius-2026-12-08/README.md)).
    **Tracked vehicle on MuJoCo and PyBullet 2026-11-21 (implemented, experimental):** a shared contact-force track
    law (`track_drive.py`) on normal-only track geometry runs fixed-flipper `lab_tracked` through the normal
    launch. It turns in place within 0.001 rad of its odometry with under 0.5 mm of drift, and stops on operator
    loss. It maps `nav_obstacle` (100 % of occupied cells within 0.1 m of the installed map) and reaches a Nav2
    goal across it 2/2 on each backend (0.011–0.034 m). **Later the same day the flipper servos were ported**
    (Gazebo's JointPositionController gains from each variant's SDF). With them the 40 Nm vehicle crosses the
    0.18 m step (3/3 per backend), climbs the five-step flight to its ledge stop (2/2) and goes up and over it
    (2/2) under the automatic flippers. As on Gazebo, fixed flippers rear and the 4 Nm flippers are back-driven
    ([receipt](docs/status/evidence/r107-tracks-backends-2026-11-21/README.md)). Angled steps there pass at 15° and
    30° (up and down), but at 45° the vehicle is deflected along the face and does not climb (Gazebo climbs). **Amphibious rover on MuJoCo and PyBullet
    2026-11-21 (implemented, experimental):** a port of the drive plugin and Fortress buoyancy (lift at the
    submerged centroid) runs the unchanged controller and shore navigation. The shore round trip passes 3/3 on each
    backend (0.07–0.11 m; Gazebo 2/2). With centre-of-shape buoyancy it had bounced at the waterline; those runs are
    kept ([receipt](docs/status/evidence/r107-amphibious-backends-2026-11-21/README.md)). **Isaac tracks
    2026-12-07 (implemented, experimental):** the shared contact-force law on Isaac: frictionless belt colliders
    authored before the simulation starts, PhysX contact reports and `apply_force_at_pos`. Fixed-flipper
    `lab_tracked` drives, turns in place (hull 2.5 mm) and reverses within 2 % of its odometry, stops on operator
    loss, maps `nav_obstacle`, reaches the Nav2 goal 2/2 (0.011–0.025 m) and crosses `generated_hills` 4/4. The
    first port by PhysX surface velocity wandered 0.2–0.6 m in turns and is kept. The articulated variants run on
    Isaac too, with flipper servos as PhysX position drives (flat hold within 0.007 rad), but the 0.18 m step is not
    climbed (0/2): the rear flippers are back-driven at the riser and the hull rears to 1.05 rad
    ([receipt](docs/status/evidence/r107-isaac-tracks-2026-12-07/README.md)). The Isaac step climb, Isaac
    amphibious and the 45° ported climb remain;
  - angled descents beyond 15° for the tracked vehicle (one track drops first and the 0.35 rad roll hold stops it).
    **Angled approaches done 2026-11-20:** the 0.18 m step is climbed at 15°, 30° and 45° off square and descended
    at 15° (2/2) in a new `terrain_step_wide` ([receipt](docs/status/evidence/r107-tracked-angled-2026-11-20/README.md)).
    **Multi-step descent done 2026-11-20:** up a five-step flight and down
    the other side in `terrain_stairs_over`, 2/2 ([receipt](docs/status/evidence/r107-tracked-over-2026-11-20/README.md)).
    **Multi-step ascent done 2026-11-20:** the
    strong-flipper vehicle climbs a five-step flight (0.9 m, 3/3) in a new `terrain_stairs_flight`. The flipper
    policy now leaves a climb on a level tread with a riser ahead, and a new ledge guard stops forward drive before
    an unseen or > 0.3 m drop, after two runs drove off the flight's 0.9 m end
    ([receipt](docs/status/evidence/r107-tracked-flight-2026-11-20/README.md)).
- **Done when:** locomotion, clearance and sensor/map missions per form.

### R10.8 — Fleet, swarm and marine GUI and experiments

- **State:** partial · **Priority:** validation V7 (code exists)
- **Have:** native Fleet/Swarm/Marine/Gait/Tracks panels with autofill; real workload producers.
- **Done when:** GUI commands exercise each claimed runtime, with measured artifacts.

### R11 — MOLAR / ProBOT-L family

- **State:** implemented, experimental (done-when met 2026-11-17); remaining items below · **Priority:** I17 (mounted sensors need the real robot's layout from the user)
- **Goal:** the user's MOLAR robots drive, carry payloads and navigate the
  detailed CELISCA floors.
- **Have:** `molar_hri` passes the GUI check (drive, lift, telescope, roller,
  Stop, watchdog) on four backends and three maps; `probot_l` passes on `nav_empty`.
  [Guide](docs/tutorials/molar-hri-simulation.md).
- **Remaining implementation:**
  - mounted sensors (needs the real layout);
  - SLAM/Nav2 on the floors: **first measured route 2026-11-15 (Gazebo, celisca_floor_1_detailed)**.
    Route A (9.6 m, multi-turn) succeeds within 0.18 m, and cancel/resume pass; the near-obstacle goal
    B fails. **2026-11-18: goal B passes** (2/2 runs, 0.09 m) after an AMCL overlay for MOLAR's
    wheel-only odometry; route A 0.08–0.12 m
    ([receipt](docs/status/evidence/r11-molar-nav-goal-b-2026-11-18/README.md)). This needed MOLAR's own controllers in every Gazebo mode, `lidar_2d`, a ±105° front scan
    (360° hit its own body) and MOLAR-sized goal selection.
    [Receipt](docs/status/evidence/r11-molar-nav-2026-11-15/README.md);
  - **CELISCA floor transfer (2026-11-17): passes** in Gazebo on `celisca_floor_1_detailed`, the
    same world as route A. The box rests on the station, 0.669 m ahead, with no retract drag.
    **R11's done-when is met.** This needed display-mode controller spawners with
    `--switch-timeout 60` and checker waits scaled for slow worlds.
    [Receipt](docs/status/evidence/r11-molar-celisca-transfer-2026-11-17/README.md);
  - payload transfer (lift + roller to a station): **measured 2026-11-15 (implemented, experimental)**.
    The deck belt (Gazebo TrackController on the private DART plugin; MuJoCo `ConveyorBelt`) carries
    a 0.5 kg box onto a station at the extended deck end, through the normal articulation interface.
    Passes 3/3 in Gazebo and 4/4 in MuJoCo on `nav_empty`
    ([receipt](docs/status/evidence/r11-molar-transfer-2026-11-15/README.md)). The belt force law is
    now shared (`robot_lab_utils/belt.py`), and a **PyBullet deck belt** (`pybullet_belt.py`) is
    implemented and unit-tested (2026-11-17). **The MOLAR PyBullet transfer passes (2026-11-17,
    evening).** The morning's "base yaws at roller start" came from the test: its station overlapped
    the extended deck's front frame, so the telescope stalled against it and its servo shoved the base
    whenever it resumed. PyBullet also ignored the declared friction of static surfaces (now applied
    below 1). With the station clear, the transfer passes once each on PyBullet, MuJoCo and Gazebo
    ([receipt](docs/status/evidence/r11-molar-transfer-station-2026-11-17/README.md); morning
    [receipt](docs/status/evidence/r11-molar-pybullet-transfer-2026-11-17/README.md)).
    **Isaac belt (2026-11-18):** PhysX surface velocity on the deck, as in Isaac's conveyor; the
    transfer passes 2/2 there, so on all four backends
    ([receipt](docs/status/evidence/r11-molar-isaac-belt-2026-11-18/README.md));
  - multi-floor operation through the fleet lift (R10.2). **2026-11-19: MOLAR rides L0 → L1 → L0**
    (2/2) as a new shared-world fleet member: its own base controller, a `base_footprint` root and
    its AMCL overlay. Its floor and Nav2 map switch at both landings. The lift drive was raised to
    4000 N with a faster integral (1600 N was too weak for car plus MOLAR); the Bumperbot ride
    still passes ([receipt](docs/status/evidence/r11-molar-lift-2026-11-19/README.md)).
    It then drives off the car to a Nav2 goal on L1 (2/2, 0.04–0.05 m); a goal that needed a turn
    beside the landing rail failed and is retained. **2026-11-20: the full native fleet transport passes** (Facility transport requests only, L0 → L1 → L0, 2/2, 183–189 s) with per-model transport goals that keep MOLAR's arrival heading; a stop short of the closed gate and a turn in the car failed and are retained; Bumperbot re-passes ([receipt](docs/status/evidence/r11-molar-transport-2026-11-20/README.md)).
  - **Open-RMF lift graph for MOLAR (2026-11-20):** implemented, experimental.
    The SDK uses the configured boarding point and directed approach/exit
    lanes, and the fleet controller uses a guarded Nav2 Spin for the
    in-car heading waypoint. The measured Gazebo L0 → L1 leg completes
    in 114.9 s. L1 → L0 is held by the scan guard during the turn before
    the closed gate on the original landing. The widened L1 layout,
    separate forward retreat and guarded waiting-point Spin allow the full
    Gazebo Open-RMF round trip (223.7 s, both maps and measured settling).
    Mixed-fleet and loaded lift rides remain open. See the
    [original runtime scope](docs/status/evidence/r11-molar-rmf-2026-11-20/README.md)
    and [return clearance follow-up](docs/status/evidence/r11-molar-rmf-return-2026-11-20/README.md).
  - **Fleet cargo (2026-11-20):** the Fleet editor can spawn a loose 0.5 kg
    reference box on the stowed MOLAR deck. The controller checks measured
    box, base and deck poses and holds motion if retention is lost.
    Loaded boarding on Gazebo `fleet_facility` retained the box in 184/184
    samples, with at most 5.0 mm relative drift. The ride and return were
    not run. [Receipt](docs/status/evidence/r11-molar-fleet-cargo-2026-11-20/README.md).
    **2026-12-07:** the loaded Open-RMF ride and return L0 → L1 → L0 passed 3/3; the box stayed on the deck in
    every sample, rose 3.00 m and drifted at most 8.6 mm
    ([round](docs/status/evidence/v7-molar-loaded-lift-2026-12-07/README.md)).
- **How to do it:** add sensors to `molar_hri.urdf.xacro`, then reuse the
  Bumperbot SLAM/Nav2 configs with the MOLAR footprint. Payload transfer
  uses the existing articulation contract (`robot_lab_utils/urdf_articulation`).
- **Done when:** a measured route plus payload transfer on a CELISCA floor.

### R11.1 — Photo-based MOLAR/CELISCA asset refresh

- **State:** done · **Priority:** explicit user request 2026-11-10.
- **Owner:** codex-hri-assets-20261110.
- **Goal:** update both MOLAR variants, manual/photo-based lift and telescope pose/limits, declared sensor frames and detailed CELISCA floor-2/3 charger geometry in the native Robot Lab.
- **Done when:** source and installed model/map paths resolve to the refreshed assets; limits/frames and actual scoped engine loads are verified and recorded. Broad missions, calibrated sensors and physical acceptance remain separate from this asset refresh.
- **Scope:** native molar1 development only; preserve unrelated dirty files and historical certificates. No FMS/AIC/PLC or physical motion commands.

- **Evidence:** `docs/status/model-map-refresh-2026-11-10.{md,json}`; 62 native tests, installed/source checks, normal-GUI PyBullet and MuJoCo controls. Broad R11 remains separate.

### R11.2 — New-photo CAD/projector/charger refresh

- **State:** done · **Priority:** explicit user request 2026-11-11.
- **Owner:** codex-photo-assets-20261111.
- **Goal:** refresh the photo-based robot, equal-width conveyor, wall-mounted charger and HRI assets; retain the existing navigation/station-transfer features.
- **Done when:** native source/installed assets and focused geometry/frame checks pass, with existing navigation/station-transfer modes retained. No broad new mission or physical acceptance claim.
- **Scope:** model/map assets and provisioners on molar1; preserve be016bd0 navigation profiles, MOLAR station-transfer GUI and unrelated work.

- **Evidence:** `docs/status/photo-model-refresh-2026-11-11.{md,json}`; 97 native checks and two package builds, nine protected source hashes retained. Scope is model/map assets, not broader R11 missions.

### R11.3 — Charger display setback

- **State:** done · **Priority:** explicit user map correction 2026-11-11 · **Depends on:** R11.2
- **Owner:** codex (whole-tree review November 11).
- **Goal:** move three visual charger assemblies 0.35 m away from cached docking goals,
  preserving registered floors and real robot targets.
- **Have:** reviewed GLB pins, regenerated visuals/collision adapters and occupancy projections.
  Mesh review confirms identical faces and only 0.35 m vertex translations. Both original source
  GLBs retain their geometry/transforms; 126 copied adapters and 136 installed assets match hashes.
  Git preserves copied CRLF bytes so source checksums survive checkout. Updated the stale 96-part
  test to the actual pinned 148/122 detail nodes; 52 focused map/MOLAR/camera checks pass.
- **Remaining implementation:** none within this display-geometry scope.
- **How to do it:** retain the reviewed pins in `scripts/provision_celisca_detailed.py`, source
  byte policy in `.gitattributes` and each map's `PROVENANCE.json`; use the guarded generator
  and SSD backups for future source refreshes. Do not shift FMS/AIC goals as a display adjustment.
- **Done when:** reviewed source geometry, native/installed asset hashes and occupancy registration
  agree, with no physical commands or navigation-profile changes.
- **Validation later:** broader docking and floor missions remain R11 acceptance.
- **Evidence:** `docs/status/charger-setback-2026-11-11.{md,json}` and
  [whole-tree review](docs/status/evidence/vacuum-camera-2026-11-11/whole-tree-review.md).

### R12 — Legged policy training

**December 31:** the feet of walking robots creep downhill on MuJoCo with its default
contacts. [Measurement, patch and rules](docs/status/evidence/r12-mujoco-foot-creep-2026-12-31/README.md);
with stiffer contacts 21 of 26 hill missions pass instead of 15. **January 1:** the A1, B2 and Go2 get these
contacts. The G1 got them later the same day: its get-up had failed with them because its joint gains reached MuJoCo up to 20 ms
late. With the gains applied in MuJoCo it got up in [all 25 falls](docs/status/evidence/r12-g1-get-up-contacts-2027-01-01/README.md).
The setting is per robot (`mujoco_sticking_contacts`) and installed. Three of the
five hill misses left are dogs that stop early: the planner ends the path up to 0.10 m from the goal and the goal
checker stops the robot 0.15 m before that end. A fourth, the A1's seed 3, was a fall while turning across a 20° slope. A checker that lets them walk on to their closest approach
[passes 34 of 41 missions instead of 31](docs/status/evidence/r12-goal-arrival-2027-01-01/README.md#results) and is installed for the
Go2, A1 and B2. On Gazebo the Go2 shows no difference (9 of 9 repeats with either checker). On Isaac the hills
had lost the friction their worlds declare; with it
[16 of 18 missions pass instead of 12](docs/status/evidence/r12-isaac-terrain-friction-2027-01-01/README.md#results). **PyBullet** runs the walking policies too now, for mapping
and navigation: [14 of 24 missions pass](docs/status/evidence/r12-pybullet-clock-2027-01-01/README.md#results) (Go2 5 of 6, A1 5, B2 4,
G1 none; 15 in a first round whose cut clock stamps made the policy miss a fifth of its ticks). The G1 crept forward at the
500 Hz physics rate; [at 1000 Hz it passes 6 of 12](docs/status/evidence/r12-pybullet-g1-rate-2027-01-01/README.md#results) instead of none and
stays on offer. On the hills it drifted while it turned at the goal; it now [steps back while it
turns](docs/status/evidence/r12-g1-goal-hold-2027-01-01/README.md#results), and 22 of 24 missions on three simulators pass instead of 17. The trainer has the same contacts behind
`--sticking-contacts` (off by default). MuJoCo's hills also pushed deeply pressed feet sideways;
[that is corrected](docs/status/evidence/r12-heightfield-feet-2027-01-01/README.md) in the trainer and, for these four robots, in the
launch: 23 of the 26 hill missions pass with it, 24 before. **January 2:** the Go2 and the A1 now walk straight, also sideways, to a goal
they would pass on one side; [36 of 37 hill missions pass instead of 31](docs/status/evidence/r12-sidestep-2027-01-01/README.md#results).
On flat ground the sidestep is off; [21 of 23 Go2 repeats pass](docs/status/evidence/r12-go2-sidestep-flat-2027-01-02/README.md#results), as before.
The missed one was an A1 route too close to a block. With the Go2's wider route clearance
[22 of 22 A1 missions pass, 21 without it](docs/status/evidence/r12-a1-route-clearance-2027-01-01/README.md#results). At 0.4 m/s the B2 walks 0.26–0.30 m/s on
the flat and stood still down a 20° plane; at the 0.5 m/s of its missions it walks about 0.4 m/s. It keeps that speed:
[23 of 24 missions pass](docs/status/evidence/r12-b2-walking-speed-2027-01-02/README.md#results), at 0.6 m/s 21, because its tightest circle grows
with the speed.

- **State:** partial · **Priority:** I13
- **Have:**
  - The GUI Training page and `legged-train` (PPO, ONNX export) for Go2, A1 and B2.
  - Tasks: walk, turn_in_place, stand, push_recovery; randomisation,
    rough terrain, stairs, hills (`--terrain slopes`, 2026-12-26), noise and actuation delay.
  - `go2_walk_r1`–`r3` pass drive screens on three backends.
  - Hill training (2026-12-26): the first B2 and A1 runs failed. The second B2 run follows forward
    and turning commands better than the deployed policy in the trainer, but crouches in the
    simulators: 0 of 6 hill missions, the deployed policy 4 of 6 at the same goals (2026-12-27); not
    adopted. All earlier four-legged policies trained here walk at about two thirds of standing height,
    because the walking task had no reward for body height. The B2, A1, Go2 and ANYmal now have one
    (2026-12-27). The third B2 run has it and no longer crouches. It is closer to the commands
    navigation sends than the deployed policy, but a third too fast forward, and it ignores slow
    turns, backward and sideways commands. In the simulators it passed 1 of 6 hill missions, the
    deployed policy 4 of 6. The later A1, Go2, G1 and ANYmal runs are finished too, and none is adopted
    ([details](docs/status/evidence/r12-slope-training-2026-12-26/README.md)).
  - Left/right symmetry (2026-12-26): `--mirror-samples` and `--mirror-loss`, for policies that turn
    well one way only. Mirrored samples teach a lopsided policy nothing (B2 r3 used 0 % of them);
    since 2026-12-27 the trainer leaves those out. B2 r4 is the first run with `--mirror-loss`
    ([options](docs/tutorials/legged-policy-training.md#what-it-trains)).
  - Slow commands (2027-01-01): `--gait-reward` pays for stepping, which cures the B2's standing still at slow
    commands. Its fourth run walks at 0.2 m/s, also sideways, and never falls in 648 starts up to 25°. It met
    [four rules](docs/status/evidence/r12-b2-gait-reward-2027-01-01/README.md#results) and still
    [lost its first three hill missions](docs/status/evidence/r12-b2-gait-missions-2027-01-01/README.md), which the deployed
    policy passed: it cannot walk uphill. Not adopted. `uphill.py` now
    [checks climbing](docs/status/evidence/r12-uphill-2027-01-02/README.md) before missions.
    [The sixth run](docs/status/evidence/r12-b2-balanced-gait-2027-01-02/README.md) has a third of the gait reward and
    climbs, but it stamps, because `--soft-landing` measured the foot speed along the shin. Not adopted. The sensor is corrected
    and the [seventh run](docs/status/evidence/r12-b2-world-landing-2027-01-02/README.md) lands softly and meets all seven
    training rules. Its 48 missions against the deployed policy are queued.
  - Quieter robots (2026-12-26): `--quiet-share`, for policies that stand still without the training
    noise. It did not cure this in the one run that used it (B2 r3).
  - [Guide](docs/tutorials/legged-policy-training.md).
- **Remaining implementation:**
  - Go2W strafe: **measured 2026-11-15.** The new wheel gains raise the vendor policy's MuJoCo strafe
    from 0.206 to 0.248 m/s. A new `wheeled_walk` task uses robot_lab's Go2W reward weights (no
    air-time reward). `go2w_walk_r2` strafes at 0.116 m/s in MuJoCo and 0.271 m/s in Isaac, and
    reverses in MuJoCo (r1: 0.006 m/s strafe, no reverse). Isaac reverse is weak (−0.077 m/s).
    [Receipt](docs/status/evidence/r12-go2w-strafe-2026-11-15/README.md);
  - Berkeley Humanoid Lite: trainer template, BHL-order export, `humanoid_walk` rewards and warm
    start implemented 2026-11-15; four runs not passed (see R5.3);
  - Go2 get-up: `get_up_roll` (potential-based roll-over shaping) trained 2026-11-17, stands 2 of 10;
    **continued to 6000 iterations (r2): stands 29/30 and gets up in a normal MuJoCo launch,
    including walk → get-up → walk switching** (2026-11-17,
    [receipt](docs/status/evidence/go2-get-up-roll-r2-2026-11-17/README.md));
  - robot_assets ANYmal (2026-11-18): `legged_templates.py` writes a training template from
    legged_gym's ANYmal C configuration, including its reward weights. r1, on the trainer's
    Go2-sized weights, only stood. r2 walks: MuJoCo drive screens 2/2, forward at 60–70 % of the
    command, spin 0.97 rad/s, weak strafe; Isaac drives except a stalled first phase
    ([receipt](docs/status/evidence/anymal-walk-2026-11-18/README.md)). r2 passes the drive check on
    Isaac in 2 of 3 runs: once it kept moving after the stop. It was trained at 53.8 kg, and the
    model now weighs 30.4 kg. A continuation at the present mass (r3) reached only 64 % of the
    0.4 m/s command (r2 87 %), so r2 stays ([evidence](docs/status/evidence/r12-anymal-r3-2026-12-27/README.md)).
    r2 also crouches at two thirds of its standing height and stands still uphill on 15° (measured
    2027-01-02). A training from scratch with the recipe of the B2's run r7 is queued, its rules are
    fixed ([r4](docs/status/evidence/r12-anymal-r4-2027-01-02/README.md));
  - Go2 stairs: the stairs curriculum is now judged against the commanded distance (2026-11-18).
    The old fixed 3 m rule held r1 at 4.4 cm rises; r2 reached level 0.5 (10 cm) by iteration 8205,
    but does not climb in deployment (see R5.2);
  - GPU training: the policy update runs on the Orin's GPU since 2026-12-26 (`--device cuda` after
    `scripts/provision_jetson_torch.sh`), 0.37 s instead of 1.40 s per iteration. Since 2026-12-27 the
    physics can run there too (`--physics warp`, MuJoCo Warp, after
    `scripts/provision_mujoco_warp.sh`). 2048 robots take 2.0–2.35 s per iteration, 512 on the CPU
    2.45 s: about four times the samples per hour. The Go2, A1 and G1 hill trainings ran there in full;
    none was adopted. The B2, ANYmal and Valkyrie have trained there as well;
  - A1 on hills: r2 turns at 0.98–1.18 of the command (the deployed policy reaches 0.02 of a
    0.5 rad/s left turn). It is 6–20 % too fast forward and 64 % sideways, without falls, in the
    trainer's measurement. In the simulators it walks at about two thirds of standing height and passed
    3 of 11 missions, the deployed policy 6 of the same 11 (2026-12-27); not adopted. r3 no longer
    crouches but walks 41 % too fast. It passed 2 of 11, the deployed policy 5 of the same 11
    (2026-12-31); not adopted. The next A1 and B2 trainings wait for the foot-contact comparison
    ([evidence](docs/status/evidence/r12-slope-training-2026-12-26/README.md)).
- **How to do it:** `robot_lab_adapter/legged_training.py`, `ppo.py` and `legged_train.py`.
  Add robots by their provisioned policy contract; train in MuJoCo; check
  through `legged_policy:=<dir>` on all backends.
- **Done when:** a trained policy performs its task in measured runs on the backends.
  Go2W strafe: simulation test shows improved lateral velocity with updated PD gains.
- **Validation later:** Isaac speed gap, navigation precision, repeats (V4).

### R13 — Robot-vacuum cleaning system (OOMWOO-class)

#### R13.1 — Core system (implemented and measured)

- **State:** partial (validation) · **Priority:** V1
- **Have:**
  - `robot_lab_vacuum_cleaning`: rooms, lanes, edges, zones, spot,
    mapping runs, no-go areas and walls, stall detector, dock, battery,
    dustbin, consumables, schedules and history.
  - The Vacuum workspace in the GUI.
  - All `cleaning_screen` runs pass in Gazebo small_house. MuJoCo, PyBullet
    and Isaac keep-out runs pass. The Gazebo bumper works (89b71ebb).
  - A live GUI session (office with Pause/Resume, keep-out zone drawn with
    the map tools) passes.
  - [Evidence](docs/status/evidence/vacuum-2026-11/README.md),
    [guide](docs/tutorials/robot-vacuum.md),
    [how it works](docs/learn/07-robot-vacuum-inside.md).
- **Repeats:** office, keep-out zone and spot have three passing runs each.
- **Second building (`celisca_floor_1_furniture`): fails so far.** The
  failures, in order, each with its fix:
  1. interference from another session's `/clock` on the same ROS domain
     (now domain 117);
  2. its own bump marks walled it in under furniture (escape added);
  3. wedged with slipping wheels, the estimate drifting 1.3 m (wedge
     detection added; cliff floor calibration fixed);
  4. stopped with "Stuck" but wrote no report (headless error report added);
  5. the estimate ended in a closed pocket of the map (rejoin added).

  The run at 7162a09a finished and docked but cleaned only 73.6 % (85 % is
  needed). It dropped 26 of 93 paths, most of room 4, while bump marks closed
  it off for a few seconds. **2026-12-26 (measured, 0 of 3):** trying
  unreachable paths again at the end was not enough: 51, 54 and 65 % cleaned,
  each ending off the dock. Twice the robot reversed into the obstacle it was
  touching until its position was lost. Once it logged 17 stalls that were not
  real and blocked its own way. It now backs off towards the side the lidar
  shows free, and a stall needs two agreeing scans against wheel odometry.
  **2026-12-27 (measured, 0 of 3):** 59 % cleaned twice, then stuck; the third
  run timed out. The cause is the simulated building: Gazebo's walls held from
  one side only, and the robot slipped into one and once right through it.
  On Gazebo the walls now hold from both sides. The third round also
  stopped 3 of 3 times at 59 %. Later repeats are in the
  [December 29 review](docs/status/evidence/repeats-2026-12-29/README.md#december-31-wall-checks)
  ([cause and limits](docs/status/evidence/v13-failing-cells-2026-12-26/README.md#on-gazebo-the-celisca-walls-held-from-one-side-only)).
- **Validation later:** more repeats; other houses.

#### R13.2 — Vacuum carpets and mopping

- **State:** implemented and measured once (2026-11-10) · **Priority:** done in
  the implementation queue; repeats are V1
- **Have:**
  - Carpet areas (a map tool) with Max-suction carpet boost; mopping jobs
    keep off carpets.
  - Clean modes: vacuum, vacuum + mop, mop only.
  - A water-tank model with refill-and-resume at the dock; a mop-pad consumable.
  - `cleaning_screen` treats carpets as no-go areas for jobs that mopped;
    reports and figures show the mop and carpet fields.
  - Core tests (29) and GUI tests pass.
  - Gazebo, small_house, vacuum + mop zone with a rug: pass. Coverage 99.4 %,
    8.13 m² mopped, 14.6 ml of water; the centre stayed at least 0.249 m from
    the rug edge (body radius 0.165 m); docked within 5.9 cm.
    [Evidence](docs/status/evidence/vacuum-2026-11/README.md).
- **Remaining implementation:** none.
- **Validation later:** the carpet-boost run (its first attempt failed to
  launch from an unrelated edit, not the vacuum code), mop-only with a refill,
  repeats.

#### R13.3 — Vacuum camera obstacle recognition

- **State:** implemented, experimental (done-when met; learned camera measured in two Gazebo jobs, 2026-11-15 and 11-17) · **Priority:** I2 (repeats/held-out rooms are V1) · **Depends on:** R13.1
- **Goal:** like commercial vacuums, a front camera recognises cables,
  socks, shoes and pet mess. The robot keeps a class-specific distance and
  shows them on the map.
- **Measured:** Gazebo, small_house copy with a cable, sock, shoe and pet
  mess: all four recognised, **0 bumper contacts**, body ≥ 0.156 m from every
  footprint by truth, `cleaning_screen` pass (86.2 %). The first run touched
  the shoe (a 2 m sighting, 16 cm off); fixed by refined positions and an
  8 cm margin. [Evidence](docs/status/evidence/vacuum-2026-11/README.md).
- **Have:**
  - a front camera on `oomwoo`: RGB-D plus a pixel-aligned semantic
    segmentation camera (`oomwoo.urdf.xacro`, `oomwoo_gazebo.xacro`), bridged
    to `/vacuum/camera/{image,depth,camera_info,labels}` in `gazebo.launch.py`;
  - `vacuum_objects.py` (`vacuum_object_detector`): projects labelled
    pixels through depth and TF to floor objects on `/vacuum/objects`. The
    segmentation detector is an *ideal* detector (simulator class labels;
    positions from depth), and its messages say so;
  - `mission.py`: remembered objects with class berths (cable 15 cm, sock
    10 cm, shoe 6 cm, pet mess 35 cm), re-routing of the active lane,
    `ignore_object` / `forget_objects`, record fields `objects_avoided` and `object_detector`;
  - GUI: object glyphs on the map; the Erase tool ignores an object;
  - `scripts/vacuum_object_world.py`: a world copy with labelled cable, sock,
    shoe and pet mess (Gazebo Label system), checked against free floor in the map;
  - tests: projection, avoidance and ignore (core), drawing and erase (GUI).
- **November 11 implementation:** the torchvision RGB detector is an installed executable,
  selected exclusively against segmentation/none in launch and GUI Setup. Missing files fail before
  simulation; detector exit shuts down its owned launch. RGB channels/padding/endianness, paired
  timestamps and calibration dimensions are checked. Checkpoint class maps are required; runtime
  downloads are disabled. Read-only capture records per-instance boxes, image hashes and scene groups.
  Training uses disjoint held-out images, checks scene/class coverage and matches inference input range.
  The GUI **Objects** page shows bounded timestamped JPEG crops from both detectors. Generated world
  footprints can feed reporting only; `cleaning_screen` now rejects swept-body overlap and stale truth.
  [Implementation receipt](docs/status/evidence/vacuum-camera-2026-11-11/README.md),
  [operator/agent guide](docs/tutorials/vacuum-camera.md).
- **November 12 initial implementation complete:** actual Gazebo fixture rendering generated 96
  source-camera views across three layouts (64 train / 32 held-out). An eight-epoch CPU run produced
  a content-addressed, locally provisioned experimental model; the GUI prefills its path and CLI
  `vacuum_detector_model:=auto` verifies its checksum. Deployment preserves the trained image transform.
  [Receipt](docs/status/evidence/vacuum-camera-model-2026-11-12/README.md).
- **November 15 multi-map retrain (implemented, experimental):** the dataset generator renders random
  layouts on free floor of nav_empty, nav_obstacle and small_house, with empty background views.
  Retrain 2 (1050 views, hflip, step LR) reaches held-out mAP@0.5 0.800 and is the installed `auto`
  checkpoint. `scripts/evaluate_vacuum_detector.py` measures it through the deployed loader. At the
  new `vacuum_detector_score` default of 0.75, d1 cable is 8/13 (was 1/13) and shoe false positives
  are 0 (were 22). Learned-camera Gazebo zone job, small_house objects: `completed`, `cleaning_screen`
  pass, 88.3 %, **0 bumper contacts**, body ≥ 0.232 m from every footprint by truth, all four
  recognised. One run on a training map; one extra cable sighting.
  [Receipt](docs/status/evidence/r133-camera-detector-2026-11-15/README.md).
- **November 17 retrain 3 (implemented, experimental):** fine-tuned from retrain 2
  (`train_vacuum_detector.py --init`) on 750 new renders, weighted to pet waste and socks, with a
  quarter of the views background-only. On the same held-out sets at score 0.75:
  - pet-waste false positives fall on every set (3 → 0, 4 → 2, 4 → 3), and dB recall rises from
    54 % to 60 %;
  - cable false positives fall on d1 and dB (2 → 0, 11 → 7) and rise on dA (2 → 4);
  - sock false positives fall on dA (10 → 6) but not on dB (16 → 17).

  Installed as `auto`. The learned-camera small_house zone job passes again: `completed`,
  `cleaning_screen` pass, 86.9 %, **0 bumper contacts**, minimum body clearance 0.286 m by truth.
  [Receipt](docs/status/evidence/r133-retrain3-2026-11-17/README.md).
- **Remaining:** sock false positives on dB (17) and pet-waste recall (60 %) are training-quality
  work. Repeats, a held-out room and real objects are validation (V1). Ideal segmentation stays the
  default.
- **History, November 12 quality gap:** held-out mAP@0.5 was 0.564. At the deployed 0.4 score threshold,
  matches/GT are cable 1/13, pet mess 4/5, shoe 8/12 and sock 3/4; shoes have 30 predictions.
  Cable misses and shoe false positives need training improvement before support promotion. These
  are source-primitive renders, not general real-object recognition. Keep ideal segmentation as default.
- **Validation later:** learned per-class recall/false positives on held-out simulator images and
  a physical object-world cleaning job with `vacuum_object_truth:=<world.objects.json>`.
- **Done when:** a recorded job in a house with these objects ends with zero
  contacts with them by truth, and passes `cleaning_screen`.

### R14.1 — Open-source counterparts for self-made robots

- **State:** initial implementation complete; broader adoption/mission acceptance partial (2026-11-12) · **Priority:** I3 · requested by the user 2026-11-10
- **Implemented:** separate `asset_turtlebot4_lite_cleaning` source variant, native bumper/four cliff sensors, stale-feedback pause, GUI opt-in and command autofill. One Gazebo `nav_empty` zone-clean/dock completed (96.8% reported coverage); bumper impact and other-map qualification remain pending. [Receipt](docs/status/evidence/counterparts-2026-11-12/README.md). Continue WAM-V, BlueROV2, Summit-XL and the remaining source-search rows.
- **WAM-V implemented:** separate `asset_vrx_wamv_h` complete source vessel, private Fortress ABI port of upstream water equations, bounded source-aware controller, native timeout, normal GUI classification/autofill and declared RGB-D kit. One clear-water source run measured 1.8785 m travel and 0.7413 rad turn; other missions/maps/waves and message-loss qualification remain pending. [Guide](docs/tutorials/wamv.md).
- **BlueROV2 candidate implemented:** separate `asset_bluerov2_heavy`, source-frame-preserving Heavy plant with native forces, bounded allocator/timeout and declared ENU/RGB-D kit. One Gazebo run measured 1.1373 m travel and 1.4250 rad turn; 2026-12-09: licence resolved (MIT meshes from the model author's `blue` repository) and the ROV probe with strafe and descent passed 3/3 on Gazebo; current response, routes and other backends remain ([round](docs/status/evidence/v7-bluerov2-2026-12-09/README.md)). [Guide](docs/tutorials/bluerov2.md). Continue Summit-XL and remaining search rows before R6.7.
- **Summit-STEEL implemented:** complete source `asset_robotnik_summit_steel` with retained source mechanics/contact model, Fortress control/friction-frame port, declared sensing kit and normal GUI defaults/autofill. One Gazebo Display run measured forward/reverse/strafe/yaw, actual sensors, source wheel bounds and 0.112 m publisher-loss travel. Higher-mode pipelines/footprint are implemented but missions remain unqualified. [Guide](docs/tutorials/summit-steel.md). Finish the remaining source-search decisions and license review; preserve the authored four-wheel-steering benchmark, since this source base is mecanum.
- **Source octopod implemented:** separate MIT `asset_light_robotics_octopod`, original 7.5 kg native plant/27 position servos and source scripted gait, GUI classification/opt-in/autofill. One MuJoCo Display run measured forward/reverse/turn, 2.45 Nm maximum force and command-loss neutral stance. Requested speed is uncalibrated (0.12 m/s requested, about 0.25 m/s measured); terrain/SLAM/navigation remain unavailable. [Guide](docs/tutorials/source-octopod.md).
- **Search pass complete:** reviewed pins and reasons for retained authored forms are recorded below and in the search guide. Tracked robots were already imported Apache-2.0 source derivatives. BlueROV2 license review found an unresolved redistribution chain; keep it a local candidate, continue R9.1 licensing before distribution. Continue R6.7 initial implementation next; broader source missions belong to the validation queue.
- **Search record:** [r14-open-source-candidates-2026-11-10](docs/status/r14-open-source-candidates-2026-11-10.md).
  Finding: the iRobot Create 3 (BSD) is already installed, and the installed,
  measured TurtleBot 4 Lite (Create 3 plus LiDAR) is the quickest open-source
  platform for the cleaning system.
- **Goal:** the lab uses open-source robots wherever a suitable one exists.
  Self-made robots stay only where none exists, with the reason recorded.
- **Why this task exists:** these profiles were authored by agents in this
  project rather than imported. The recorded reasons:
  - the historical octopod/centipede search found no suitable model (the octopod finding is superseded by the November 12 MIT source integration), per the
    [October 14 research](docs/NEXT_EXTENSION_GUIDE.md#upstream-candidates-researched-on-october-14);
  - the robot has no published model: OOMWOO's hardware is not frozen;
  - imported models lacked working actuation for the lab's simulators.

  For several of them, no thorough search was recorded.

  | Self-made profile | Open-source candidates to check (verify license and model quality) |
  |---|---|
  | `oomwoo` (robot vacuum) | Adopted as separate `asset_turtlebot4_lite_cleaning`; one native Gazebo zone-clean/dock measured, contact/other maps pending |
  | `lab_rov` | `asset_bluerov2_heavy` experimental source candidate implemented and one physical control run measured; package MIT/root text and third-party mesh license review pending before adoption |
  | `lab_usv` | Adopted as separate experimental `asset_vrx_wamv_h`; native Fortress source control measured, broad qualification pending |
  | `ackermann_car`, `rear_steer_car`, `anti_ackermann_car` | Retain benchmarks: reviewed MIT Racecar original model license is TODO; ROS2 mirror shares 36 mesh blobs without resolving original asset licensing. No matching rear/anti-steer source established in this pass |
  | `mecanum_car` | Adopted separate `asset_robotnik_summit_steel`, complete BSD-3-Clause base; Gazebo source control/sensing measured, higher missions pending |
  | `four_wheel_steer_car` | Retain benchmark: Ranger source asset license unresolved; MIT omni4WS sample has coincident steering/rolling wheel colliders and lacks physical effort limits. No source-preserving ready plant adopted |
  | `lab_tracked`, `lab_tracked_articulated` | Already Apache-2.0 Gazebo Sim source model and declared actuated derivative; original seven-link/six-joint geometry verified against source SHA. Preserve IDs and scoped receipts |
  | `lab_octopod` | Adopted separate MIT Light Robotics source octopod; scripted MuJoCo control measured, speed/terrain/higher-mode acceptance pending |
  | `lab_snake` | Retain benchmark: reviewed candidates have missing license text/template authors, fixed-base topology, or CAD without a complete bounded physics plant; exact pins in search record |
  | `lab_amphibious`, `lab_centipede` | Retain authored benchmarks: reviewed amphibious research does not establish a licensed wheeled land/water plant; no complete matching twelve-leg/six-segment source was found in this bounded pass. Source octopod is an eight-leg alternative |
  | `quadrotor_sitl` (display) | already superseded by the real PX4 `px4_x500` |

- **How to do it:**
  1. For each row, search the ROS index, Gazebo Fuel, `robot_descriptions`,
     MuJoCo Menagerie, URDFHub and GitHub. Record each candidate in
     `docs/status/asset-sources-2026-10-05.yaml`, with revision, license,
     completeness (inertias, collision, actuators, sensors) and ROS 2 / simulator compatibility.
  2. Choose only complete, redistributable models. Provision with
     `scripts/provision_extension_assets.py` as a **new** profile. Keep the self-made
     profile and its evidence; never replace it in place.
  3. Connect the existing controller for that class: cars → car controller,
     mecanum → holonomic controller, ROV → marine allocator, vacuum →
     `robot_lab_vacuum_cleaning`, which runs on any robot with `supports_room_vacuum`.
  4. Record the outcome per robot in this table: adopted, rejected (why) or
     none found.
- **Done when:** every self-made robot has a recorded search result, and
  each adopted counterpart drives under its class controller on one backend.

### R14.2 — Elephant Robotics myAGV Pro

- **State:** implemented (2026-11-13); validation partial · **Priority:** I0 (user top priority, 2026-11-12) · **Owner:** claude (from codex, on the user's request 2026-11-13)
- **Goal:** integrate the official myAGV Pro from the [vendor guide](https://docs.elephantrobotics.com/docs/myAGV_Pro_en/) as a normal complete robot in Robot Lab.
- **Have:** separate BSD-3-Clause `asset_elephant_myagv_pro`, complete official CAD visual model/inertias/sensor mounts, geometric corner mapping, declared lab contact/compliance adapter, bounded native holonomic control, all measured passive-joint states, LiDAR/IMU/RGB-D, native GUI family/tags, Drive/strafe and automatic algorithm/command selection. Gazebo Display forward/reverse/strafe/turn/neutral/command-loss are measured. One normal-GUI Nav2 topic goal in `nav_empty` settled at 0.125 m / 2.23° actual body error. [Guide](docs/tutorials/myagv-pro.md) · [receipt and retained failures](docs/status/evidence/myagv-pro-2026-11-12/README.md).
- **Portable variant (2026-11-13):** `asset_elephant_myagv_pro_rollers` (vendor wheel mass/inertia split into a core plus 15 free FUJI rollers, MIT) drives in MuJoCo, PyBullet and Isaac: forward/reverse/strafe/turn/neutral/publisher loss measured in each; source mass imported exactly in PyBullet (20.336 kg) after empty frames stopped getting Bullet's default 1 kg; a full Nav2 mission passed in PyBullet.
- **Remaining implementation:** none for the base. Hardware serial/charging and complete vendor arm-equipped composites need their actual contracts (also R5.9); no fictitious SDK or generic mock-hardware grant. The CAD mass (~20.316 kg) differs from the documented hardware 40 kg; physical mass/tire calibration remains separate.
- **How to do it:** `scripts/provision_myagv_pro.py` pins `elephantrobotics/agv_pro_ros2` at `d3851c768d2e887eef7ad79fc4dcb9a928b070ac`; `robot_lab_utils/myagv_pro.py` owns explicit adaptations. Keep source assets/recipes/negative traces on SSD. Portable real rollers or a backend-supported directional contact model are required before enabling another engine; do not reuse Fortress XML there as if it worked. Preserve conservative wheel limits, joint/body feedback, geometric corner mapping and proper source mounts. DWB RotateToGoal and goal-checker XY thresholds must match; source-specific Jetson sampling budget is intentional.
- **Done when:** source-backed robot launches from the GUI with real motion/joints/sensors/Stop on each advertised backend, compatible pipelines are implemented and exact limitations are visible. Current Gazebo Display and one Nav route have receipts; other backend adapters stay gated until implemented.
- **Validation later:** localization/2D/3D acquisition missions, additional map/backend routes, furnished obstacles, loss/reset histories, hardware SDK operation and calibrated dynamics. Keep other implementation tasks behind this new user priority.

### R14.3 — Elephant myAGV Pro mobile manipulator

- **State:** partial, experimental · **Priority:** I0a (after R14.2, user request 2026-11-12) · **Owner:** codex for the F100 and planning follow-up
- **Depends on:** R14.2, existing R5.7/R5.9 arm adapters.
- **Goal:** add the official arm-equipped myAGV Pro as a complete mobile manipulator alongside the base.
- **Have:** `asset_elephant_myagv_pro_pro630` (`provision_myagv_pro.py --variant pro630`): the roller base plus the official myCobot Pro630 from `elephantrobotics/mycobot_ros2` `d42ff61a` (BSD-2-Clause, the URDF the official MoveIt package uses), composed by `robot_lab_utils/myagv_pro630.py`. Source kinematics, axes, limits, collisions and meshes; declared estimates for arm mass (8 kg), speeds (1 rad/s), effort caps and the deck mount. Bounded position control, Stop, heartbeat watchdog and base interlock on the shared URDF articulation contract, with per-profile `base_motion_limits`. Generic GUI *Mobile arm* page (`robot_lab_gui/urdf_arm_controls.py`) for any profile whose articulation declares `panel: arm`; family `elephant_myagv_pro630` under Mobile manipulators / Arm on omnidirectional base. Drive and arm screens pass in PyBullet, MuJoCo and Isaac; the GUI page passed live on PyBullet ([evidence](docs/status/evidence/myagv-pro-2026-11-12/README.md#myagv-pro--mycobot-pro630-r143-2026-11-13)).
- **2026-11-20:** `asset_elephant_myagv_pro_pro630_f100` uses the official
  Pro630 F100 mount and linkage from `mycobot_ros2` `b8176c2`. The MuJoCo
  Display variant has one finite-effort jaw actuator, five passive followers
  and **Open / Close** in Mobile arm. Both Pro630 variants have bounded
  MuJoCo **Plan pose → Execute plan** for the source flange. The F100 is held
  while planning arm motions. Each completed a small live GUI flange move on
  `nav_empty`. The F100 also has separate pads derived from the vendor CAD,
  a nominal grasp frame and a millimetre opening command.
  [Guide](docs/tutorials/myagv-pro.md#use-the-f100-gripper-in-mujoco) · [GUI receipts](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md).
- **2026-11-20 fetch candidate:** MuJoCo Display with **Enable experimental
  robot workflows** adds a pick/carry/place request for the short-block
  variant of **Mobile fetch lab**. The plan uses the source pad frame and
  calibrated jaw stroke. It requires bilateral load from the selected object,
  an unsupported lift, and a supported release. The private pickup plan
  passes. Early loaded fixtures lost the block during lift.
- **2026-11-21:** With calibrated jaw inertia and fresh bilateral pad
  checks, the normal GUI lifted the block 46.3 mm unsupported and carried
  it to the drop table in MuJoCo Display. With the closer dock and measured
  loaded-contact planning, run 11 completed supported release, arm retreat
  and base clearance. [Evidence](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-fetch).
- **Experimental Nav2 fetch:** MuJoCo Nav is selectable with experimental
  workflows enabled. The GUI waits for the transit action and requests it
  explicitly. The loaded leg still requires both costmaps to acknowledge the
  payload footprint. The first live trial lifted 42.9 mm and received both
  acknowledgements. It ended on the held-arm interlock. The pause handling
  and F100 costmap and transit settings are implemented. The first full retry
  at the declared caps kept bilateral load through a carry timeout. Held J1
  oscillation was measured. The MuJoCo Navigation profile now applies
  source-bounded servo damping. A normal GUI run then completed loaded
  Nav2 transit, terminal handoff to docking, supported release and backing
  away in 218.17 s on `mobile_fetch_lab_f100`.
  [Earlier timeout](docs/status/evidence/r143-pro630-f100-2026-11-20/nav-gui-declared-limits-timeout.json) ·
  [Measured completed fetch](docs/status/evidence/r143-pro630-f100-2026-11-20/nav-gui-fetch-confirmed.json).
- **PyBullet Display:** the normal `nav_empty` GUI reached Open, Close and
  the calibrated 54 mm opening with all five passive followers. The camera
  renders on demand to preserve control feedback. Loaded Bullet missions
  remain open. The first loaded run reached closure, but the block shifted
  and only one pad registered force. A private candidate can reopen,
  retract and reapproach once from a fresh supported pose. In the precision
  docking trial, 34/51 first-closure samples had bilateral force and all
  34 exceeded the 0.01 rad follower tolerance. Opening and retracting moved
  the block another 17.9 mm. The retry now rebuilds its plan after observing
  the settled block and base. The method remains experimental.
  [Loaded trial](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-precision-dock-grasp.json).
  A fixed-base replay at the measured pickup pose passed 19/19 sampled
  bilateral closures within 0.01 rad with added transmission inertia and
  tuned gear solving. The private launch can apply those settings without
  adding follower motors. A mobile fetch is still required.
  [Transmission sweep](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-loaded-transmission-sweep.json).
  The first mobile retry stopped above the block. One replan reduced the
  projected tool drift from 17.63 mm to 4.97 mm. The bounded check now allows
  a second correction if drift is measurably decreasing.
  [Mobile retry](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-reanchor-drift.json).
  A later GUI trial with the private transmission settings lifted the block
  46.2 mm and began the loaded retreat. Right-pad force then dropped to zero
  and the executor stopped with the payload footprint retained. The direct
  carry controller now accepts optional speed and acceleration limits. The
  Bullet trace separates load outside the pad bounds from measured pad load.
  The first low-speed candidate stopped above the block at 30.25 mm of
  projected drift, outside the existing 30 mm gross limit. The loaded
  ramp still needs a physical carry run.
  [Carry receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-loaded-carry-pad-loss.json).
  **2026-11-27:** with the same physical linkage, half-speed loaded drive
  and a two-second ramp, the private PyBullet trial lifted 44.8 mm and
  kept both pads loaded to the destination. Final docking stopped after
  the base entered the circular clearance margin of the drop table.
  The executor can now check an oriented, padded base sweep for a short
  recovery to a target that still satisfies the circular clearance rule.
  Supported release remains open.
  [Loaded-dock receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-loaded-final-dock-2026-11-27.json).
  A repeat with the installed experimental profile completed the normal
  PyBullet Display GUI fetch in 265.22 s. It lifted 44.3 mm, retained the
  payload during carry with 8.5 mm maximum drift, released it on the table
  and backed away 0.571 m.
  [Full-fetch receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-full-fetch-2026-11-27.json).
  [GUI evidence](docs/status/evidence/r143-pro630-f100-2026-11-20/bullet-gui-gripper-confirmed.json).
- **Isaac Display:** the F100 imported with one powered shaft and five
  passive followers. The normal GUI on `nav_empty` reached both presets
  and measured 53.995 mm for a 54 mm command. Both named pad colliders were
  identified in the actual robot export. The loaded trial measured up to
  5.89 N on the right pad and zero on the left, then stopped before lift.
  [Loaded trial](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-loaded-closure-timeout.json).
  The base settled 0.0091 rad from the heading frozen into the pickup plan.
  An optional check above the block waits for fresh feedback from a stopped
  base and can replan from the measured pose and supported payload.
  A private `drive.isaac_rgbd_on_demand` option suppresses frame readback
  when no one subscribes to the RGB-D topics. The configured camera rate
  returns with a subscriber. With both options enabled, the next live run
  reduced projected drift from 6.89 to 0.14 mm. The left pad still registered
  zero force in all 44 closure samples. The other jaw colliders registered
  zero on both sides. The real-time factor impact remains pending.
  [Closure receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-reanchor-one-sided-closure.json).
  An opt-in open-jaw alignment now uses fresh tool and payload positions
  after descent. The measured replay requested about 5.2 mm of lateral
  correction and produced a collision-checked alignment, close and lift
  path. The live task still requires fresh alignment and bilateral load.
  **2026-11-22 (Claude takeover):** the IK rotation step is declared per
  arm (the F100 keeps the exact step it was developed on). Two Isaac samples
  docked 9.5–13.4 mm off and their reanchor replan found no descent IK.
  With a 5 mm dock tolerance the base docked about 3 mm off, the replan, the
  live 6.6 mm alignment and `down_to_grasp` passed, and `align_grasp` then
  timed out with joint 4 at 0.0113 rad (limit 0.01). The F100 profile now
  docks to 5 mm. Later that day a raised 25 mm alignment gave the first Isaac
  F100 bilateral closure (2.77 / 4.34 N) and a 40 mm lift; its carry hit the
  wall-clock drive limit, and drives now time on the simulation clock.
  Alignment levels off at 2–3 mm in most runs, which closes one-sided, and
  the carry and place remain unfinished
  ([runs](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md)).
  [GUI evidence](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-gripper-confirmed.json).
  **2026-11-27:** the normal experimental GUI reached `clear` after the
  carry, placement and supported-release gates. The 950 s wall budget
  interrupted the final back-away before a terminal result was recorded.
  The installed-profile repeat stopped one-sided at close with about
  6 N on the left pad and zero on the right.
  [Trial receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-final-clearance-timeout-2026-11-27.json) · [Repeat](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-replayed-one-sided-close-2026-11-27.json).
  **2026-11-28:** bounded actual-pose gravity compensation brought the
  residual to 0.96 mm. The normal experimental GUI lifted 47.5 mm with
  both pads loaded, carried with 15.4 mm maximum drift, confirmed stable
  support after release and backed away 0.577 m. The task completed in
  894.03 wall seconds on `mobile_fetch_lab_f100`.
  [Completed Isaac fetch](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-gui-full-fetch-2026-11-28.json).
- The normal GUI and command line load the backend-specific fetch profiles
  when experimental assets are enabled. PyBullet selects the loaded-drive
  and coupling settings. Isaac selects on-demand RGB-D and live grasp
  alignment. The installed model retains its measured MuJoCo settings.
- **2026-11-28 Harmonic mounted screen:** simulation-rate, force-bounded
  position control replaced the oscillating arm effort loop in the development
  model. Direct commands under gravity opened the shaft to 0.550 rad and
  closed it within 0.000034 rad. All five passive followers tracked within
  0.0000063 rad. The base moved 451 mm forward and 111 mm sideways. The
  latter missed the 150 mm gate. The experimental ROS adapter exposes the
  shared drive and manual arm controls for further qualification.
  [Reproduction and receipts](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#mounted-harmonic-test).
- **2026-11-28 Harmonic loaded hold and carry:** after an aligned cradle
  was removed under gravity, the mounted F100 held the 40 g block and
  drove 271 mm. The observed finger-link loads stayed above 2.47 and
  2.59 N and the block drifted at most 3.3 mm relative to the flange.
  This run stopped before placement. The updated fixture measures custody
  relative to the moving flange and requires contact with the delivery
  support after release.
  [Mounted carry receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-mounted-unsupported-carry-2026-11-28.json).
- **Mounted fixture completed:** with the flange-relative cargo check, a
  repeat drove 271 mm, kept the short block within 3.4 mm of its initial
  flange offset and released it on the inserted delivery support. The
  support sustained 0.392 N as the finger-link load dropped to zero. This
  is an assisted fixture run through direct controls.
  [Mounted supported release](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-mounted-supported-release-2026-11-28.json).
- **2026-12-03 Harmonic Display:** the standard Launch tab now starts the
  isolated Harmonic runtime with the selected short-block workcell. With
  experimental workflows enabled, Open and Close measured 0.9974 and
  0.0026 rad, the 54 mm request measured 53.68 mm, and End session exited
  cleanly. On the same registered workcell, the normal keyboard velocity
  mux drove 432 mm forward and 110 mm laterally. The 150 mm strafe target
  remains open. Independent odometry observed the block at its pickup pose.
  [GUI workcell receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-workcell-gripper-2026-12-03.json).
  [Workcell drive receipt](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-workcell-drive-2026-12-03.json).
- **2026-12-17 Harmonic Display:** the normal GUI completed a truth-guided
  fetch on the short-block map. The original convex gripper housing now
  uses its hull and closure holds the shaft command at bilateral pad contact.
  Lift was 42.2 mm, maximum carry drift 21.4 mm. The block stayed aligned
  inside the support after retreat and the robot drove clear.
  [GUI result](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-fetch-2026-12-17.json).
- **December 17 strafe:** feedback, capsules and explicit friction measured
  82, 29 and 77 mm respectively. Retained the original rollers and command
  law, which reached 110 mm in the December 3 workcell.
  [Comparisons](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-strafe-feedback-2026-12-17.json).
- **December 19 drive experiments.** At 400 Hz the installed
  [keyboard mux check](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#december-1819-drive-results)
  measured 153 mm, then 143 mm. This misses repeatability and leaves
  the default at 1000 Hz. A 500 Hz trial reached 139 mm and 2000 Hz
  reached 53 mm. The roller inertia experiment reached only 0.1 mm.
  The [400 Hz GUI delivery](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-fetch-400hz-2026-12-19.json)
  stopped before lift after the grasp retry failed to settle.
- **December 19 repeats.** [At 1000 Hz](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#roller-traction-and-loaded-repeats)
  the low transverse friction trial passed both four-second strafes at
  292 and 294 mm. A loaded run stopped before lift on wrist error.
  PyBullet Display repeated the delivery with 8.9 mm maximum carry drift
  and the block remained in place through withdrawal.
- **December 20.** [The revised tread](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#december-20-workcell-trials)
  reached 192.5 and 191.9 mm sideways before command release at 1000 Hz.
  Loaded lift lost one pad. The Harmonic bridge now supplies the measured
  tool pose for alignment. The separate PyBullet Navigation GUI trial
  reached 31.9 mm lift and stopped before the loaded Nav2 leg.
- **December 20 loaded turn.** [The measured flange correction](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#turning-with-the-block-and-settling-the-wrist)
  reduced the grasp error to 0.39 mm and allowed lift. The loaded turn
  stalled. The workcell now uses lower transverse friction and bounded
  yaw correction. The PyBullet Nav2 approach now times the pregrasp
  stop in simulated seconds after a 4.71 mm drift rejection.
- **December 20 deliveries.** [The revised Harmonic workcell and Isaac](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#december-20-deliveries)
  completed the short-block fetch including withdrawal in 541.25 s
  and 776.93 s. PyBullet Navigation lifted 45.7 mm, updated both
  costmaps and lost right pad contact during the Nav2 turn.
- **PyBullet handoff.** [The slower Nav2 leg](docs/status/evidence/r143-pro630-f100-2026-11-20/pybullet-navigation-handoff-2026-12-20.json)
  retained both contacts. The final approach stalled. The docking speed
  floor now applies after loaded scaling, within the speed cap.
- **PyBullet Navigation delivery.** [The revised docking controller](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery)
  completed the loaded Nav2 handoff, supported release and withdrawal
  in 549.48 s. Peak carry drift was 10.8 mm. The block stayed in place.
- **December 20 upright turn.** [The revised travel controller](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-drive-turn-2026-12-20.json)
  reached 92.8° and 97.1° in 12 s and moved 286 and 301 mm sideways before
  release. The extended arm keeps the loaded turn limits. Navigation
  receipts now compare AMCL with time-matched simulator odometry when available.
- **December 21 walled delivery.** [The PyBullet GUI](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#december-21-pybullet-navigation)
  completed the F100 fetch on `mobile_fetch_lab_f100_walled` in 493.51 s.
  Ground-contact friction anchors kept the rollers free to rotate. The
  scan-time AMCL error was 19.6 mm at handoff. Docking still uses simulator
  feedback. The open and walled fixtures share the same pickup geometry.
- **Open room comparison.** The same controller delivered and withdrew
  in 488.67 s. During carry, median lidar returns were 166/640 in the
  open room and 640/640 in the walled room. AMCL error at the handoff
  scan was 128.7 mm in the open room.
- **December 21 camera delivery.** [The PyBullet walled-room run](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-pybullet)
  used three overhead RGB-D frames to plan pickup. The first attempt
  stopped at 39 mm of lift. Requiring 1 N on each pad before lifting
  yielded a 47 mm lift and verified delivery and withdrawal in 518.96 s.
  The onboard stream stays available alongside the optional GUI preview.
- **December 21 MuJoCo camera deliveries.** [The GUI fetch](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-mujoco)
  used overhead RGB-D in both Navigation rooms and walled Display.
  Each lifted the block 46.7 mm and withdrew after placement. With
  the original AMCL configuration, handoff scan errors were 4.9 mm
  (walled) and 123.0 mm (open). Direct docking used simulator feedback.
- **December 21 open-room localization.** The new robot and room
  calibration uses the AMCL beam model. [One MuJoCo rerun](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#open-room-laser-model)
  reduced the median carry error from 107.6 to 11.1 mm and the handoff
  error from 123.0 to 6.2 mm. The Mobile arm panel shows the matched
  error and scan age during a Nav2 leg.
- **Isaac overhead camera.** Experimental Display now maps the second
  render slot to the fixed pickup camera on both F100 tables. The bridge
  routes the frames and camera calibration to `/pickup_camera`. The
  original robot camera and the separate wrist profiles remain available.
  The [first Isaac pickup](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-isaac)
  stopped before lift with only one pad loaded. Final alignment now
  compares measured tool feedback with the overhead estimate.
  The [open-room Display retry](docs/status/evidence/r143-pro630-f100-2026-11-20/isaac-rgbd-display-open2-2026-12-21.json)
  corrected 6.66 mm of error to 1.02 mm, lifted 47.4 mm and completed
  direct delivery and withdrawal in 1,029.18 s.
- **PyBullet open-room camera.** Publishing the block pose at the
  odometry rate cleared the stale feedback failure. The [loaded handoff](docs/status/evidence/r143-pro630-f100-2026-11-20/pybullet-rgbd-nav-open8-2026-12-21.json)
  measured 6.5 mm of AMCL error. The robot stopped on loss of left
  pad contact during docking. Loaded acceleration now follows the
  simulator clock while commands renew on the steady clock.
  The [open-room retry](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-open-room-delivery)
  delivered and withdrew in 511.91 s with 8.0 mm handoff error.
- **Harmonic overhead camera.** Both F100 Display rooms now have
  on-demand pickup RGB-D, with a single renderer and a separate ROS
  bridge. The [first camera check](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-gazebo-harmonic)
  exposed a saturation mismatch. The Gazebo binding now accepts the
  measured lid color.
  The [retry](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-rgbd-display-open3-2026-12-21.json)
  aligned to 0.32 mm but stalled on one jaw. Closure now limits shaft
  lead to 0.026 rad while the pads acquire the block.
- **Laser docking.** In experimental MuJoCo and PyBullet Navigation the
  last 12 cm of each approach and the stopped-pose check now use the
  full table edge in `/scan`. The [MuJoCo open-room run](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#laser-docking-in-navigation)
  completed RGB-D pickup, loaded Nav2 handoff, placement and withdrawal.
  The two stopped estimates differed from simulation by 0.72 and 2.44 mm.
- **Earlier laser acquisition and reverse travel.** F100 Navigation now
  acquires the edge during run-up when visible, rechecks it for each
  reverse leg and stops if tracking fails. Mobile arm shows beam count
  and span. The [fourth Gazebo attempt](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-rgbd-display-open4-2026-12-21.json)
  exposed flange oscillation after raised corrections. Harmonic now waits
  a simulated second and checks five measurements. The [open-room retry](docs/status/evidence/r143-pro630-f100-2026-11-20/gazebo-rgbd-display-open5-2026-12-21.json)
  reduced error from 5.28 to 0.53 mm and completed camera-guided Display
  delivery with verified withdrawal in 558.25 s.
  The [walled MuJoCo run](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#walled-approach-and-reverse-travel)
  tracked the two edges from 0.63 and 0.65 m, completed both laser
  reverse legs and verified withdrawal in 248.19 s.
- **December 23 localized approach.** F100 Navigation now uses the
  map-to-base transform before laser acquisition. A missing or stale
  transform stops the approach. Mobile arm shows transform age, then
  the measured edge. The [first two PyBullet laser attempts](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-centerline-dropout)
  stopped with the payload still held. The scanner now centers the
  640 bins around the missing axial return. The [open-room retry](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-localized-delivery)
  delivered the block and verified withdrawal in 513.11 s.
- **Overhead survey.** For Navigation with RGB-D, use three overhead
  frames to plan the pickup standoff, then acquire fresh frames after
  docking. Mobile arm shows how far the two estimates differ.
- **Short can.** [The walled variant](docs/tutorials/myagv-pro.md#try-the-short-can)
  adds a 40 g cylinder with its own inertia, collider and overhead
  RGB-D profile. It shares the block room's static occupancy grid.
  [MuJoCo Navigation](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-in-the-walled-room)
  completed a 46.8 mm lift, loaded handoff, placement and withdrawal
  in 232.39 s after three stops on earlier revisions. The planner
  prefers a +90° wrist orientation and requires 2 N on each pad.
  Peak carry drift reached 24 mm of the 30 mm limit.
  [PyBullet Navigation](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-short-can)
  completed the same task in 507.22 s with a 42 mm lift and 6.1 mm peak drift.
- **After those runs.** The controller rejects pickup images buffered before
  the final laser stop. The GUI qualifier checks both sets of timestamps,
  both map approaches and the outward and return laser fits. In overhead
  Navigation, placement uses the delivery scan for planar arm and held-object
  coordinates. Simulator feedback still supplies height and safety checks.
  [MuJoCo repeated the can delivery](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#planning-placement-from-the-delivery-scan)
  in 243.26 s on `264ddd2c`. Both pad centres were tracked for 1,780 samples.
  PyBullet still needs a repeat with this planner.
- **Two-table pickup.** F100 overhead Navigation now plans pickup from
  [a fresh view of both tables](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#two-table-pickup-geometry).
  The GUI shows the lateral correction. The qualifier checks both arm plans
  against the scans. [MuJoCo delivered the can in 228.63 s](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#two-table-pickup-and-scan-based-placement).
  [MuJoCo repeated the delivery with calibrated height](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#calibrated-height)
  in 227.95 s. PyBullet lost contact during Navigation recovery on repeat.
  Its loaded Nav2 goal can now wait and replan once. [PyBullet delivered
  on December 28](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-on-december-28)
  with two-table laser alignment, calibrated height and a load footprint
  derived from RGB-D and encoders. Both costmaps confirmed the polygon.
  [MuJoCo repeated the check](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-with-encoder-monitoring-on-december-28-and-29)
  and delivered with a peak encoder estimate of 3.19 mm over 1,565 samples.
  PyBullet stopped at 31.9 mm against the 30 mm transport limit. Its
  next lift fell short. Verify the slower loaded turn during a full repeat.
- **[Short can in Display](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#short-can-across-simulators-on-december-27).**
  Isaac and PyBullet delivered and withdrew. MuJoCo stopped on stale
  feedback. After waiting for fresh feedback, MuJoCo delivered and
  withdrew on December 28. Isaac repeated its delivery.
- **Harmonic short can.** [The December 26 Display run](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#harmonic-short-can)
  lost right pad contact on lift. The controller now meters the can grip
  separately and allows extra travel only with both pads loaded.
  The [next attempt](docs/status/evidence/r143-pro630-f100-2026-11-20/README.md#harmonic-alignment-window)
  stopped before closure. Tool sampling now continues between joint
  settle events while the final target is held. A stable 10.01 mm tool
  offset then exceeded the 8 mm correction limit. The can planner now
  rotates the arm model with the measured chassis tilt. Alignment reached
  1.16 mm, then bilateral contact failed during lift. Slowing to 0.10 rad/s
  still lost the right pad on December 28. The 2 N bilateral close
  timed out. A stiffer wrist then achieved closure at 2.64 N per pad, but
  the right pad lost contact during lift. Keep lift paused on contact loss.
- **F100 carry feedback.** Pressure centre readers now cover Isaac named
  pad contacts and Gazebo synchronized sensor pairs. The GUI retains peak
  movement and the last valid pad forces on a failed carry. Launch shows
  interrupted can trials separately from earlier successes. Isaac recorded
  245 pressure centre samples on December 28. Gazebo carry remains open.
- **Remaining implementation:** address failures in localized delivery,
  extend can pickup across backends and reduce simulator dependence in
  arm alignment and custody monitoring.
- **How to do it:** preserve the vendor flange and follower transforms, one
  shaft effort budget and the real measured linkage. Build on the existing
  source planner and R5.9 grasp/release contract.
- **Done when:** met for the composed robot and bounded arm control. Gripper and planning are follow-ups under R5.8/R5.9.
- **Validation later:** repeat the walled camera fetch, check MuJoCo
  open-room Display, Isaac and Gazebo walled Display and both PyBullet Display rooms with RGB-D. Repeat
  the open-room beam runs before relying on AMCL for docking.

### R14.4 — Contributor integration course

- **State:** implemented (2026-11-13) · **Priority:** I0b (after R14.3, user request 2026-11-12) · **Owner:** claude (from codex, on the user's request)
- **Depends on:** current source-backed integration recipes.
- **Goal:** explain how a new contributor adds robots, maps and related components, including normal GUI integration.
- **Have:** beginner course part 2 in `docs/learn/`: [9 · Extending the lab](docs/learn/09-extending-the-lab.md) (prerequisites, file map, seven-stage integration path, what "supported" means), [10 · Adding a robot](docs/learn/10-adding-a-robot.md) (source pin/license, model checks, declared estimates, profile fields, feature-gated modes, articulation, provisioning, screens, troubleshooting), [11 · Adding a world and map](docs/learn/11-adding-a-world-and-map.md) (SDF, generated MJCF, occupancy generation, spawn/initial pose, per-simulator checks) and [12 · Putting it in the GUI](docs/learn/12-putting-it-in-the-gui.md) (families/variants, taxonomy, experimental modes, control pages and how to write one, algorithms and dispatch, docs library, evidence/roadmap/ledger, checklist). Worked example: myAGV Pro and Pro630. Listed open in the GUI docs library (*Extending the lab*), the course map and the tutorial index; diagrams rendered.
- **Remaining implementation:** none.
- **Done when:** met; chapters are reachable in the GUI and the tutorial index and use only real paths and commands.
- **Validation later:** clean-host contributor walkthrough (a new person adds a robot and a world by following the chapters) remains under R9.

### R14.5 — Robot status markers in the GUI selectors

- **State:** implemented (2026-11-13, user request) · **Priority:** I4a · **Owner:** claude
- **Goal:** the robot drop-down lists show, at a glance, whether a robot works (measured), works only in
  experimental mode, or is display-only, and in which modes.
- **Have:** `robot_lab_utils/robot_status.py` classifies each robot per selected simulator from recorded
  evidence only (newest generated support matrix, `asset-runtime-support.yaml`, profile `measured_screens`)
  and the profile's modes/controls. `robot_lab_gui/status_markers.py` decorates the family and variant
  popdown rows (symbol, colour, mode letters; values stay exact IDs); a status line and legend sit under
  the selectors. `measured_screens` added for measurements after the last matrix (lab amphibious/snake/USV/
  tracked, WAM-V, BlueROV2, Summit-STEEL, octopod, TurtleBot 4 Lite cleaning, myAGV Pro variants and Pro630).
  Tkinter `focus_get` crashed every focus-loss stop check while a list was open; `workspace_ui.focused_widget` fixes it.
  [Guide](docs/tutorials/gui-quickstart.md#read-a-robots-status-in-the-lists).
- **Remaining implementation:** none. The [December 26 matrix](docs/status/evidence/support-matrix-2026-12-26/README.md) adds newer
  drives and missions; `measured_screens` still supplies the screens that the indexer cannot read.
- **Done when:** met.

### Stabilization patches (P1–P9)

| Patch | State | Remaining | Priority |
|---|---|---|---|
| P1 BHL/Go2 localization regression | done | keep the feedback cadence | — |
| P2 GUI neutral input | partial | physical joystick trial (enable, axes, neutral, unplug, Space, close); kit and dry run ready 2026-12-10, needs a gamepad and an operator | V12 |
| P3 Celisca geometry/navigation | partial | both bases in the remaining cells, obstacle routes | V2 |
| P4 MuJoCo speed | implemented | Registered engine, implicitfast and 1.05× pacing on two headless large maps | I18 |
| P5 four-wheel steering | partial | repeats (R5.6) | V3 |
| P6 mecanum | partial | repeats (R5.6) | V3 |
| P7 legged/humanoid policies | partial | model-specific contracts (R5.2, R5.3, R12) | I13 |
| P8 PX4 drone | partial | other maps, moving obstacles (R5.10, R5.11) | I5 / V5 |
| P9 source mass on every backend | implemented | PyBullet done 2026-12-23: 59 profiles were up to 9 kg too heavy, all now load at their authored mass ([round](docs/status/evidence/p9-pybullet-source-mass-2026-12-23/README.md)). MuJoCo done 2026-12-23: 54 profiles ran at a wrong mass, all 149 free-moving ones now match their source; Husky also gets its authored tyre friction. ANYmal walks better; the A1 now sits on its 0.70 forward limit (1/3) and the Go2 turns less in place ([round](docs/status/evidence/p9-mujoco-source-mass-2026-12-23/README.md)). Isaac done 2026-12-23: 17 of 98 profiles were too heavy, all 17 now match; ANYmal walks there now ([round](docs/status/evidence/p9-isaac-source-mass-2026-12-23/README.md)). Not matched on Isaac: KUKA iiwa (its base authors zero mass), TIAGo (0.26 kg light) | I8 |

#### P4 — MuJoCo large-world speed

- **State:** implemented · **Priority:** I18
- **Have:** steps about 2× faster with identical contacts (Labbot
  celisca_floor_1 RTF 0.31 → 0.675; hospital 0.13 → 0.344).
  [Evidence](docs/status/evidence/p4-mujoco-step-2026-10-12/README.md).
- **Done 2026-11-14 (implemented, experimental):** profiled with
  `profile_period_s:=`. Changes:
  - static flex culling: identical contacts, step 2.55 → 1.66 ms;
  - each tick lasts exactly the simulated time it advances (240 Hz ticks of
    two 2 ms steps had capped every world at RTF 0.96);
  - oversleep is paid back from the next sleep;
  - scan and camera run on their own thread from state snapshots.

  Live nav RTF: Labbot celisca_floor_1 0.675 → 0.806, Bumperbot 0.832,
  celisca_floor_2_furniture 0.989, hospital 0.344 → 0.431, nav_obstacle
  0.983 ([evidence](docs/status/evidence/p4-mujoco-culling-2026-11-14/README.md)).
- **2026-11-20:** a conservative cached shortlist reduces repeated AABB
  work for large static-flex worlds. The final overlap predicate and meshes
  are unchanged. Compiled wall checks match contacts and trajectory. On a
  208-bound, 32-geom culling-only benchmark, median calculation time drops
  from 345 to 85 μs. The live loop profiler now reports `static_flex_culling`
  separately. Celisca and hospital navigation RTF still need remeasurement.
- **2026-11-21 (measured, not adopted):** CoACD convex decomposition of `celisca_floor_1` (530 hulls)
  puts 17.5 % of the free map cells inside a hull, so it cannot replace the flexes
  ([receipt](docs/status/evidence/p4-convex-decomposition-2026-11-21/README.md)).
- **2026-12-08 (measured, not adopted):** step time grows 0.047 ms per
  1,000 static flex elements, and MuJoCo 3.17 does not skip rigid world
  flexes. Only 17,715 of celisca_floor_1's 70,029 collision faces are
  coplanar, so flat-region convex geoms would remove a quarter at most.
  Quadric simplification by 30 % already leaves original surface 3.2 m from
  the result (whole small parts removed). Neither keeps the contacts
  ([measurement](docs/status/evidence/p4-collision-reduction-2026-12-08/README.md)).
- **December 26 implementation.** [Private MuJoCo 3.12.0 build and
  comparison](src/robot_lab_mujoco/vendor/static_flex/README.md) for
  immutable world flexes. It reuses vertex positions and element bounds
  on consecutive steps of the same model and data. Disabled by default.
  The [CELISCA floor 1 probe](docs/status/evidence/p4-static-flex-2026-12-26/README.md)
  matched contacts, forces and motion exactly over 400 steps including a reset.
  Median step time fell from 2.354 to 0.367 ms.
- **Labbot comparison.** The offline tool also accepts a bridge XML dump
  and a spawn pose. It compares straight and turning wheel inputs with a
  reset. The live profiler counts confirmed reuse calls.
- **Launch option.** The [GUI](docs/tutorials/gui-quickstart.md#experimental-mujoco-speed-option)
  offers the private engine for Labbot and Bumperbot after that world's
  contact probe succeeds with `--register`. Launch checks the library and
  XML and linked mesh hashes before setting the spawner environment.
- **December 27 measurements.** [At rest with Nav2 active](docs/status/evidence/p4-static-flex-2026-12-26/README.md#december-27-ros-clock-and-labbot-contacts),
  Labbot rose from 0.610 on CELISCA floor 1 and 0.301 on the hospital
  to 1.000 on both. Bumperbot also measured 1.000 on both, rounded to
  three decimals. The 1,600-step Labbot replays matched exactly on each
  map. The hospital run included 4,139 mesh contact records.
- **[Moving missions](docs/status/evidence/p4-static-flex-2026-12-26/README.md#moving-navigation-at-62f45550).**
  Three of four passed at 0.998911–1.000001 RTF. EGL cleanup errors were
  absent. Labbot aborted both goals in the hospital.
- **[Implicit wheel integration](docs/status/evidence/p4-static-flex-2026-12-26/README.md#wheel-integration-and-moving-missions-at-d0f1c8f4).**
  Both robots passed both maps on seed 1 at 0.999832–0.999999 RTF.
  Both GUI options are experimental. [Four implicitfast comparisons](docs/status/evidence/p4-static-flex-2026-12-26/README.md#december-28-contact-comparison-with-implicitfast)
  matched over 1,600 steps each. Only the hospital wheel replays touched
  flexes.
- **[December 29 moving trials](docs/status/evidence/p4-static-flex-2026-12-26/README.md#december-29-moving-missions-above-real-time).**
  Headless seed 1 completed 4/4 at 1.049159–1.050006 RTF with the
  registered private engine, implicitfast and the optional 1.05× pacing
  cap. This closes P4 for the two measured maps and robots. The standard
  engine, interactive rendering and other maps have separate performance.
- **Done when:** RTF ≥ 1 on the large worlds, with the same contacts.

---

## 6. Where to find details

| Topic | Document |
|---|---|
| Current measured state | [CURRENT_STATUS](docs/status/CURRENT_STATUS.md) |
| Ledger (machine-readable state and owners) | [platform-status.yaml](docs/status/platform-status.yaml) |
| Session start and handoff | [AGENT_HANDOFF](docs/AGENT_HANDOFF.md) |
| Fleet, aerial, marine, multi-leg working notes | [REMAINING_WORK_GUIDE](docs/REMAINING_WORK_GUIDE.md) |
| R10 sources and design | [NEXT_EXTENSION_GUIDE](docs/NEXT_EXTENSION_GUIDE.md) |
| Assets, worlds, extensions | [ASSET_EXTENSION_GUIDE](docs/ASSET_EXTENSION_GUIDE.md) |
| Stabilization patches | [PATCH_EXECUTION_GUIDE](docs/PATCH_EXECUTION_GUIDE.md) |
| Robot readiness order (motion → SLAM → navigation) | [AI_ROBOT_READINESS_GUIDE](docs/AI_ROBOT_READINESS_GUIDE.md) |
| Large files | [STORAGE](docs/STORAGE.md) |
| Beginner course | [docs/learn](docs/learn/README.md) |
| Old roadmap text, dated narratives, negative results | [archive/ROADMAP-2026-11-10](docs/status/archive/ROADMAP-2026-11-10.md) |
