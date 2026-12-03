# Remaining work: agent execution guide

November 28: start with the [current checkpoint](status/CURRENT_STATUS.md#november-28-checkpoint)
and take the next open item from the [implementation queue](../ROADMAP.md#3-implementation-queue).
The [handoff](AGENT_HANDOFF.md) covers the current F100, Stretch and Panda
evidence. Use their resolved GUI settings and receipts when changing
controllers or planning. Scope new outcomes to the tested robot, fixture,
backend and execution path.

## Continue manipulation from the November 28 checkpoint

- **F100 on Isaac.** In the GUI select the Pro630 + F100, Isaac, Display,
  **Mobile fetch lab → Short block for F100**, and experimental workflows.
  Follow `fetch_block` from the open-jaw alignment through pickup, carry,
  `drop_table` release and final back-away. The installed profile uses the
  existing PhysX gravity feedforward with a shared drive and compensation
  budget. Preserve the shaft effort cap, passive followers and pad-force
  thresholds. Archive the resolved profile, stage log and terminal report.
  [GUI procedure and qualifier](tutorials/myagv-pro.md#experimental-fetch-with-the-f100).
- **F100 on Gazebo.** The installed Fortress physics-5 interface and the
  newer physics-7 mimic constraint are different contracts. The Harmonic
  Bullet Featherstone fixture now tracks all five followers and transmits
  a known external wrench to the single shaft. Reuse its mounted gripper
  geometry, effective shaft inertia and effort cap. Bilateral contact on the
  short block is measured (2026-11-28): judge contact per finger link, use the
  scoped sensor topics, and keep the block clear of the `left3` bar. Run
  `scripts/provision_harmonic_ros2_control.sh` for the isolated, pinned
  Harmonic build. Its printed prefix links to `libgz-sim8`. Apply the
  prefix only to the Harmonic launch. The system Humble package stays
  available for Fortress. Prepare with `scripts/prepare_f100_harmonic.py`
  and `--arm-control native`. This setup keeps ROS 2 wheel commands and
  moves the bounded arm position control into the physics update. Run the
  [mounted qualifier](status/evidence/r143-pro630-f100-2026-11-20/README.md#mounted-harmonic-test)
  on the prepared variant for unloaded shaft, follower and chassis feedback.
  The mounted block fixture measured unsupported hold, loaded travel and
  supported release under gravity. Reuse flange-relative custody and the
  named support load. The experimental Harmonic Display route stages the
  selected workcell through the normal Launch tab. Qualify per-pad contact
  in that world and integrate the loaded Fetch workflow using the existing
  pick/place state machine and its independent object pose and release gates.
  [Measured fixture](status/evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-linkage-fixture-2026-11-28.json) ·
  [Humble build instructions](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html#building-from-source) · [Gazebo Physics 7 mimic feature](https://gazebosim.org/api/physics/7/classgz_1_1physics_1_1SetMimicConstraintFeature.html).
- **Stretch loaded transport.** Reuse the tested original Stretch camera
  pickup on `mobile_manipulation_lab_cylinder`. The native Navigation
  workflow adds a destination and a named delivery support after the stow
  checkpoint. Record both costmap acknowledgements, the owned Nav2 action,
  independent base position, contact on both pads while carrying and the
  supported release. Use `scripts/qualify_stretch_loaded_gui.py --output <SSD-directory>`
  under Xvfb with the checkout sourced and the physics lock held. The
  qualifier uses the normal Run and Arm controls and the matching tested
  pinch offset. The link-frame repair passed loaded transit with a 98 mm
  endpoint error. The center of the bench exceeded the arm's reach after
  that arrival. The qualifier now uses the near-side support offset and
  telescope alignment. Preserve the geometry gate during renewal.
  2026-11-28: the full delivery passed 3/3 with this qualifier (Claude).
  Next: the same delivery on other backends and maps.
  [Camera setup](tutorials/rgbd-object-targets.md) · [Native task controls](tutorials/native-object-tasks.md).
- **Panda workcell.** Use the authored `workcell_rgbd_pose` and RGB-D target
  binding for the cube. Record camera error before planning and actual
  object motion at lift and release. For the stepped part, the grasp is on
  the declared post and the whole foot must fit on the support. Run the
  measured MuJoCo fixture after changing shared geometry or custody logic.
  [Workcell and compound payload guide](tutorials/urdf-arm-pick-place.md).

November 3: [curved AUV planning, bounded terrain/backend adapters and concurrent fleet missions](status/curves-terrain-concurrency-2026-11-03.md) are implemented. Read the [source/measurement receipt](status/evidence/curves-terrain-concurrency-2026-11-03/README.md) and [native GUI guide](tutorials/curves-terrain-concurrency.md) before changing these paths. Continue the exact unresolved per-model/backend and floor/parking cases, preserving all historical certificates.

Newest implementation: [facility queues/recovery, marine interruption and aerial formation routes](status/workflow-continuation-2026-11-02.md). Do not rebuild these workflows or infer their full acceptance from fixtures. Empty-car recovery and a single-member two-stop floor queue have real receipts; concurrent passenger missions, new aerial route flights, marine saved-map/obstacle/current/loss and terrain cases remain. Preserve exact source/runtime certificates and complete the remaining implementation before broad campaigns.

Latest November 2: [automatic native fleet lift transport](status/evidence/automatic-floor-transport-2026-11-02/README.md) completed one Bumperbot L0-L1-L0 with autonomous boarding, map/costmap transitions and settled exits. The GUI Facility request is implemented. A real native SDK L0-L1-L0 mission also passed in 359.063 wall seconds; actual SDK process-loss/resumption held the car and required explicit re-enablement. Broader multi-robot cases remain separate. Full platform acceptance remains partial.

Latest November 2 continuation: [observation-bound fleet energy, separate floor/AMCL frames and native RMF door/dock routes](status/fleet-continuation-2026-11-02.md). Preserve the source/runtime certificates, gap-to-unknown energy model, scoped upstream serializer correction and measured floor ride. Next: wider SDK conflict/loss, marine and terrain workflows; the automatic native and SDK lift round-trips now have their own receipts. Full platform acceptance remains partial.

Updated November 2, 2026 after [the measured fleet floor transition](status/evidence/fleet-floor-map-transition-2026-11-02/README.md) on `master`.
Read [the current delivery](status/workflows-2026-10-27.md),
[actual receipt](status/evidence/workflows-2026-10-27/README.md),
[handoff](AGENT_HANDOFF.md) and [ledger](status/platform-status.yaml).
The roadmap owns full acceptance. Earlier certificates retain their exact
source/model/map/backend/mission scope; initial implementation is separate.

The seven missing registrations are restored. Do not repeat the completed
catalog repair or rebuild the native aerial launch, fleet queue, map export,
marine sensor or gait navigation integrations. Preserve their current code
and real scoped measurements. Full R10/platform acceptance remains partial.

## Working rules and first commands

### Continue the latest implementation

- **Facility:** reuse `fleet_transport_queue.py`, `fleet_transport.py` and
  `fleet_lift_recovery.py`; do not bypass the controller's reservations to make
  a queue move. A peer parked on an exit landing deliberately blocks dispatch.
  Post-exit parking is implemented with source-valid unoccupied slots, owned
  Nav2 acknowledgement and independently settled body. Complete its actual
  multi-member floor campaign before claiming unattended multi-member floors.
  The facility explicitly declares bounded 900/300/180 s total/phase/route
  wall budgets for slow-host parking missions; observation/ownership gates remain.
  Preserve FIFO bounds, all-member observation freshness and loss-to-new-request
  behavior. The single-member two-stop floor queue is now measured; keep concurrent cases separate.
- **Aerial:** `aerial_swarm_route.py` and the native editor already implement
  source-static Plan/Execute. Keep planner tokens/generations, fresh captured
  starts, swept peer checks, FCU-time settling and owned worker cleanup. Do not
  put sleeps in the coordinator executor to wait for its own subscriptions.
  Next actual mission: short two-anchor two-FCU route, independent body endpoints,
  Hold and Land/disarm; larger groups/observed obstacles are separate cases.
- **Marine:** preserve `_try_replan`/`_poll_plan` cancellation generations and
  neutral watchdog input. Reuse `auv_routes.py` and its pinned Dubins solver:
  source −X travel, 1 m flow run-up, 10–30 m turn radii, native thrust/fin
  bounds, depth/source clearance and clear terminal braking are implemented.
  Retain the actual gentle tank-curve receipt and tight-turn failures. Add
  further directions/depth/obstacle/current/loss and acquired-map missions. Do not label
  `/marine/current` as a sensor or claim current-optimized route costs.
- **Terrain/additional forms:** reuse `gait_terrain.py`, the native source
  servo/contact adapters and level-source differential relief. Measured
  support/slip confidence and reach/drop rejection are implemented. Preserve
  pinned Fortress force serialization, exact native encoder conversions,
  massless-frame corrections and Isaac low-relief triangles. Complete the
  remaining per-model/backend terrain, loss/reset and higher-mode cases; no truth XY correction,
  teleported recovery or generic controller on a source-incompatible body.
  The octopod 10 simulation-second travel / 2 second hold screen now passes
  on all four engines. Preserve the sole source-controller `/gait/state`
  owner and separate SDK `/gait/plant_state` diagnostics; use the explicit
  600 s wall budget for the slow SDK case, with unchanged live feedback gates.
- **Release:** preserve exact existing certificates, classify new software as
  implemented/mission-pending, and retain all failed trials. The remaining
  map/actor/backend, manipulation/perception/policy, applied-seed/concurrency,
  comparison and clean-host tasks below are still required.

Work on the existing `master`, claim a concrete ledger scope before changes,
and preserve other owners' work. No extra branch/worktree without a user request.
Keep all generated assets, checkouts, caches, logs, builds and bags on SSD.

```bash
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
git status --short --branch
git rev-parse HEAD
run_dir=$(mktemp -d "$ROBOT_LAB_RUNTIME_ROOT/remaining-work-20261027-XXXXXX")
```

Read STORAGE.md. The PX4 relocation is complete: do not repeat it. Use native
PX4 `-d`, bound trials/logs and clean up every owned descendant even if the
launch root already exited. Ground/marine use **Fortress 6.18**; PX4 uses
**Harmonic 8**. Keep ROS domains and Gazebo partitions separate between live
sessions/diagnostics. Do not mix plugin ABIs or share `/clock` accidentally.

Implement first; broad validation follows. Build changed packages and use
bounded diagnostics to resolve concrete integration faults. Limits, neutral
enablement, Stop, watchdogs, ownership and actual terminal handling belong in
the initial code. Tests, counts and received messages never establish a mission.

## Delivered baseline to preserve

- **152 robot profiles / 82 selectable families**, **54 worlds / 42 families**.
  Seven historical vendor/Panda IDs are back; stale code certificates expose
  explicit experimental candidates, while geometry/control mismatches cannot.
- **Fleet:** actual shared-world queues, traffic yielding/resumption, coverage,
  optional Humble RMF adapter and native controls. A position-swap mission and
  a source-bound isolated two-goal batch have measured physical results.
- **Aerial:** native multi-FCU launch/GUI, two to four separate identities,
  frames/ports/leases, fresh takeoff seals, latched inputs, FCU time integration,
  startup settling and owned cleanup. Actual two-vehicle flight/landing exists;
  the nav_empty two-drone range-reference formation/operator-loss case now passes. Other maps/groups/behaviors remain open.
- **Marine:** native ROV/AUV forces; real motion-derived DVL plus separate
  sonar/pressure, spawn-heading-aligned IMU estimation, RGB-D/depth registration,
  actual flushed map export/protected reload/localization and bounded missions.
  The ROV's saved-map route has an independent body trace. AUV maps created
  before the heading-reference fix cannot be reused as corrected maps.
- **Multi-leg:** retained KDL chains and continuous support, native source PD,
  2D/3D sensing/mapping/export/reload, AMCL/Nav2 and native goal/spine controls.
  Hexapod saved-map Nav2 returns success with body motion; octopod exports a
  real populated 3D database. These are scoped diagnostics, not terrain passes.
- **Experiments:** the fleet producer dispatches real routes and independently
  measures body endpoints, speed and settling. The GUI snapshots a fleet preset
  into an isolated queue. Random patterns/simulated completion are removed;
  results require producer/specification/trace identity and actual cleanup.

The new native producer implementation is in `extension_workload.py`, `extension_contract.py` and `extension_result.py`; fleet reset is `fleet_reset.py`. Use `provision_tracked_physics.py` only to provision/reproduce the private SSD tracked engine, and keep it scoped to that launch. Source truth-clock and native range measurements must stay separate from FCU estimates. Gait independent body headings include the configured CAD-to-drive offset, and goals wait for active Nav2 lifecycle. Do not replace these with synthetic passes.

Snake mapping/acquired-map Nav2, surface-vessel acquisition/two-goal arrival, AUV automatic acquisition and actuated flippers are delivered, with [actual receipts](status/evidence/native-forms-2026-10-30/README.md). Preserve the instant wheel Jacobian/current rolling-contact model, mean-segment frame/scan reprojection, fixed world/map prior and hold-shape arrival. Preserve separate fixed/actuated tracked variants and real force-PID/target bridges. These are named cases, not universal terrain/backend acceptance.

The [facility guide](tutorials/fleet-infrastructure.md) names actual door/lift/dock interfaces and source constraints. Source-bound actuator readback/authored charging, automatic native transport, real SDK L0-L1-L0 and active SDK process-loss/resumption hold are delivered with named single-member receipts. Broader concurrent/other-base/floor missions and calibrated energy remain. These are software/simulator tasks. Do not use a global energy flag to qualify sources; preserve exact description/runtime certificates, and leave missing observation coverage unknown. Reuse the delivered source fixtures and unique dock results.

## Immediate continuation after the November 2 fleet delivery

1. Preserve `fleet_building_graph.py` and the official native `graph.parse_graph`
   path. It generates actual L0/L1 lift sessions; both official supervisors are
   launched. Do not revive the unexecuted legacy `lift_session_graph` metadata
   prototype or use an unavailable `lift_door_open_make` Python factory.
2. Preserve observed-floor SDK plan starts, exclusive floor/AMCL transforms,
   guarded car-only graph lanes and hidden internal destinations. Native Facility
   transport and real SDK round-trips have distinct source/mission receipts in
   [the automatic transport evidence](status/evidence/automatic-floor-transport-2026-11-02/README.md).
3. Retain fixed landing gates, 3 mm leveling, source-matched upper walls/unknown
   space, scan gating and both costmap acknowledgments. Keep the car's last
   commanded target after requests cease: following measured height caused the
   retained return-trip failure. Stop/loss deliberately holds measured targets.
4. Extend to Labbot and concurrent conflicting floor/dock requests, peer occupancy,
   member/contact loss and recovery. The measured SDK process-loss case holds
   mid-shaft and stays disabled after resumption; it does not recover to a floor.
   Any recovery must require explicit ownership and observed safe interlocks.
   The GUI two-place round-trip macro is implemented; the measured SDK case used
   two separate patrol requests, so keep that qualification boundary.
5. Preserve source/runtime-bound energy and gap-to-unknown behavior. Calibration,
   connector sensing and RMF automatic energy scheduling remain separate work;
   do not use the old global flag or nominal RMF costs to qualify them. Continue
   the aerial/marine/terrain queue after the remaining concrete fleet features.

## Ordered next work

| Order | Task IDs | Concrete next result |
|---|---|---|
| 1 | R10.3 | Preserve the measured nav_empty two-drone range-reference formation/operator-loss case; extend other behaviors/maps, 3–4 members and member loss |
| 2 | R10.4–R10.5 | Preserve measured AUV acquisition and surface route; complete their saved localization and marine obstacle/current/loss missions without accepting degenerate registration |
| 3 | R10.1–R10.3 | Complete RMF conflicting/infrastructure routes, coverage, larger fleets and physical contact/loss screens |
| 4 | R10.6–R10.7 | Per-model saved-map goals, terrain/slip/recovery and source-appropriate backend implementations |
| 5 | R10.7 | Preserve complete sprung amphibious/snake/surface/tracked implementations; extend source-appropriate terrain, force adapters and higher modes |
| 6 | R10.8 / R4 / R8.3 | Preserve delivered real native producers and measured fleet batch reset; extend saved-map/obstacle cases, seeds, contacts/clearance and wider matrices |
| 7 | R6 and older queue | Remaining reviewed maps, car/perception/manipulation/policy-transfer/comparison/release work below |

## 1. Preserve catalog restoration

Relevant code: `scripts/provision_extension_assets.py`, utilities
`asset_support.py` and `installed_assets.py`, GUI `launcher.py`,
`test_asset_provision_preservation.py`.

The repaired IDs are `asset_turtlebot3_burger`, `asset_turtlebot3_waffle`,
`asset_turtlebot3_waffle_pi`, `asset_turtlebot4_standard`,
`asset_turtlebot4_lite`, `asset_husky`, and `menagerie_franka_emika_panda`.
Provisioning merges existing profiles/registry entities and report siblings
on full as well as source/entry-scoped runs. Use cached source pins; do not
run a full import just to repair one profile. Single-model repair supports
`--kind robots --source mujoco_menagerie --entry franka_emika_panda --no-download`.

Do not rewrite historical qualification hashes. Code-only mismatches can expose
candidate workflows through `allow_experimental_assets:=true`; changed geometry
or control resources cannot. The GUI's experimental toggle, default algorithms,
mode gates and exact command must agree. New runtime acceptance needs new
source-qualified measurements on each claimed robot/backend/task.

## 2. Fleet and real experiment completion

Relevant utilities: `fleet_session.py`, `fleet_controller.py`, `fleet_motion.py`,
`fleet_missions.py`, `fleet_rmf_adapter.py`; GUI `fleet_tab.py` and
`experiment_queue.py`; benchmark `fleet_workload.py`, `workload_contract.py`
and `concurrent_runner.py`.

Preserve unique real spawn/home vertices, timed RMF departures, scoped task
identities and route progress, lifecycle readiness, fresh physical peers, scan/
separation bounds, checked retreat poses and bounded yield retries. Yielding
suspends/resumes the original task; it does not manufacture success or cancel.
Already-separated bodies may retreat from the soft buffer; overlap/closing
commands remain stopped. Do not remove physical obstacles when a member leaves
swarm participation.

Reproduce remaining RMF conflicts with actual two-body missions before adding
larger fleets. Add doors/lifts/battery infrastructure only with real adapters;
energy stays unknown otherwise. Coverage produces source-clear sweep waypoints,
not measured sensor coverage completeness. Record real member/task outcomes,
contacts, raw source poses, loss and scoped reset without fabricated metrics.

Real batches use `robot-lab-fleet-workload --spec ...` through the isolated
runner. Fleet goals name actual IDs and world coordinates. Results bind the
producer/spec/trace, actual tasks and independent settled endpoints. Batch-wide
reset now stops/invalidate its workload and uses `fleet_reset.py` to observe
actual member pose/localization/settling and clock continuity. Preserve occupied
destination refusal and owned cancellation. Do not replace it with a generic
`/robot_lab/reset` call against a fleet.

## 3. Aerial continuation

Relevant adapter files: `aerial_swarm_model.py`, `aerial_swarm_runtime.py`,
`aerial_swarm_controller.py`, `px4_swarm_worker.py`, `px4_ros_controller.py`;
bringup `aerial_swarm.launch.py`; GUI `aerial_swarm_tab.py`.
Read [the operator guide](tutorials/aerial-swarm.md).

Native multi-FCU launch/GUI is implemented. Preserve per-instance locks,
`-d`, IDs/ports/namespaces/frames, actual settled spawn priors, model envelope,
single-use geometry seals, operator generations and group-takeoff rejection.
Settling/integration use FCU simulation time; command and telemetry watchdogs
use wall time. Startup alignment freezes at first accepted Takeoff and never
corrects flight from truth. Cleanup must survive ROS node destruction errors.

Continue from the actual source/trajectory receipt, including earlier failed
checks and altitude drift. Compare FCU height/targets and independent Gazebo
body height through takeoff, hold and group movement. Keep altitude/formation
accuracy distinct from flight/arming. Preserve the measured range-reference
case and actual collision/noise sensor input; extend other behaviors, member
loss, worlds and larger groups without treating GNSS/barometer cases as qualified. Aerial
and ground sessions remain separate simulator plugin ABIs.

## 4. Marine continuation

Relevant utilities: `marine_sensors.py`, `marine_navigation_model.py`,
`marine_pipeline.py`, `marine_navigation.py`, `map_archive.py`, native ROV/AUV
controllers; bringup `marine_simulator.launch.py`, `auv_simulator.launch.py`;
GUI `marine_controls.py`.

Preserve sensor-only estimation with configured initial position/heading. The
native Fortress IMU starts with a spawn-relative heading: align that heading
once to the configured physical hull yaw, including Tethys' CAD forward -X.
Do not feed simulator pose corrections into estimation. DVL motion samples
must not be replaced by sonar-callback zeros. Sonar remains a directional ray.
No native DVL plugin exists in the installed Fortress build; use the explicit
emulation rather than declaring a missing plugin operational.

Preserve positive native added-mass coefficients, source propulsion/fin bounds,
explicit trim and AUV cruise/coasting limits. Ahead waypoints use estimated
heading and the source forward axis. AUV planning requires a forward transect
and clear coasting corridor; arbitrary stop-and-pivot paths remain unsupported.
The AUV camera kit is massless and keeps source collision/force geometry.
Copied worlds must retain source-relative mesh/texture resources.

ROV visual/ICP and AUV conservative geometry registration consume actual depth.
Reject ambiguous/degenerate correspondences instead of permitting false map
corrections. Save uses actual RTAB-Map backup/SQLite nodes and occupied points;
reload uses a protected copy with source-world/estimator contracts. Uncertain
or stale localization does not authorize navigation. Continue actual AUV and
obstacle/current/loss missions, retaining every failed plan/body trace.

## 5. Multi-leg and additional forms

Relevant utilities: `gait_model.py`, `gait_controller.py`, `gait_odometry.py`,
`gait_sensor_relay.py`, `gait_pipeline.py`, `map_archive.py`; native MuJoCo
`joint_pd.py`/`gait_contacts.py`; GUI `gait_controls.py`.

Preserve the complete source chains and their KDL lifetimes. Newly landing
swing feet cannot become continuous stance samples. Actual IMU/contact/joints
produce odometry; truth is visualization/tilt/independent measurement only.
Keep scan/camera fixed extrinsics, map-to-odom corrections and saved initial
poses separate from source body spawning. SLAM map and navigation costmap
subscriptions must both use `/gait/map`.

Source gait schedules, force/velocity/joint limits, physical leg count, massive
roots, terrain spawn rays and reset/ownership barriers remain unchanged. Phase
and spine controls apply to actual targets and require re-arm. Extend actual
saved-map goals to every model, then terrain/slip/recovery and source-appropriate
backend forces/controllers. Centipede, wheeled snake, surface vessel and native tracked/actuated-flipper
variants are complete sources with distinct controllers and grouped GUI controls.
The complete sprung amphibious source, native wheels/propellers, shore transition,
hybrid sensing, RGB-D mapping and autonomous shore round trip are now delivered.
Preserve `amphibious_controller.py`, `amphibious_planning.py` and native
`amphibious_drive.cc`: no pose writes, higher motor limits or static body holds.
The rigid version unloaded wheels after turning; retain its failure/source
archive and use passive suspension. Other terrain/world/backend and acquired-map
missions remain separate. Do not relabel the USV or tracked model.
For snake work use `serpentine_model.py` / `serpentine_odometry.py`, not foot IK.
Do not replace exact instantaneous wheel-centre kinematics with planted-foot
constraints or reduce the wave amplitude at a terminal goal. MuJoCo IMU
acceleration remains a gravity approximation and is not used by that estimator.
For flippers use `generate_articulated_tracks.py`, `tracked_control.py` and
GUI `tracked_controls.py`; preserve original source link geometry and force
limits. Native target bridges are required. The flat angle/Drive case does
not establish terrain or Nav2 for the articulated variant.

## 6. Finish maps, extension workloads and the older queue

For R6, use `scripts/{integrate_external_worlds,provision_extension_assets}.py`,
map conversion/occupancy/terrain tools and the native Worlds tab. Preserve
Celisca's 20% resize, detailed-floor metre conventions, furniture collision,
selected-world spawns and existing exports. Install complete, licensed worlds
with real resources and reviewed occupancy origin/scale/connected regions.
Finish terrain-provider/manual workflows, attribution and height conventions;
Isaac contact tests are simulator work. Add class-specific actor, multi-floor,
terrain and aerial missions. Metadata-only diverse-map tests do not create worlds.

For R10.8/R4/R8.3, preserve the delivered Nav2/fleet/native-extension producers,
queue snapshots and result contracts. Extend further saved-map/obstacle cases
through `robot_lab_benchmark/workload_contract.py`, execution and GUI status.
Reuse process isolation/resource accounting, source identities and raw traces.
Cancel/reset must invalidate actual work. No randomized metrics or preset PASS.

After extension implementation, resume these existing obligations:

- R5.5/R5.6: car parking heading/remaining detour aborts; 4WS/mecanum patterns,
  mapping/reset and obstacle routes. Keep true body/heading/footprint checks.
- R5.2/R5.3/R12: reliable turns, terrain/get-up and additional robot-specific
  policies. Go2's first run is already trained/exported; measure deployment
  rather than repeating training because an old summary still says ongoing.
- R5.7–R5.9/R11: remaining arms and stable grasps, combined mobile tasks, MOLAR
  sensors/SLAM/Nav2/payload transfer and simulated multi-floor routes.
- R5.10/R7.2: actual mapped-obstacle drone flight and sensor-loss interruption;
  Isaac image noise and Gazebo calibration discrepancies.
- R7: substantive, correctly named algorithms in every requested category and
  fair shared-input comparisons. Preserve existing real offline/live comparisons.
- R8/R9: exact backend/concurrency cells, licenses/clean-host reproduction,
  seven measured comparison tutorials and an evidence-generated release gate.
  Keep existing qualified host/cell results; broad parents remain partial.

## Completion and handoff contract

For every delivered feature, record robot/variant, map, backend and version,
task/algorithm, source/config/asset hashes, GUI-generated command, requested and
applied seed, raw observations, measured outcomes, thresholds, interruptions,
cleanup and retained failures. Store large artifacts on SSD and a small receipt
plus producer/reference under `docs/status/evidence/`.

Build changed packages and verify installed module/launch/executable parity.
Run focused checks appropriate to the change. After missing implementation is
delivered, run the separate broader mission matrix. Preserve acceptance bounds;
process exit, unit tests, import counts or an action's success flag alone do not
establish a physically settled mission.

Update README, ROADMAP, current status/checklist, ledger implementation versus
qualification fields and GUI availability/Health together. Set a task to `done`
only when its declared acceptance is met; otherwise use `partial` with the exact
next action. Keep hardware-only work explicitly separate. Commit on `master`
and push when requested. A handoff ends with what changed, measured evidence,
what remains, the next task and any exact dependency that prevents progress.
