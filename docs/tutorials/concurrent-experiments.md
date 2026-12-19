# Real queued and concurrent experiments

The October 27 native continuation adds **Marine route**, **Marine map acquisition**, **Gait navigation**, **Gait map acquisition**, **Aerial swarm formation** and **Aerial swarm operator loss**. Marine goals are world XYZ; gait goals are world XY/heading degrees. Acquisition takes a requested physical travel distance. Choose the corresponding native Marine/Gait launch; aerial/fleet jobs snapshot their editor. Actual controllers, acquired artifacts and independently settled endpoints drive the results. AUV acquisition still uses its explicit forward-route/SLAM/native Save workflow; automatic AUV acquisition remains open. [Measured cases](../status/native-workflows-2026-10-27.md).

Fleet Reset stops and invalidates the owned task, then measures actual fleet reset/localization/settling and world-clock continuity. Occupied destinations are refused. Measured 11/11 for two- to eight-member sessions on December 1 ([round](../status/evidence/v7-fleet-reset-during-mission-2026-12-01/README.md)). A run that has finished refuses Reset: its result stands. Large shared worlds may need `readiness_stall_s` in the run spec (default 10 s; Gazebo's clock pauses while members load) and `startup_s` in the fleet workload (default 45 s; eight members used 240 s). Native FCU/contact/map sessions use cancel/relaunch to preserve estimator consistency.

October 9 adds an implemented subprocess coordinator. Physical concurrency,
overload and mission qualification follow the initial feature implementation.
Historical generated R8 demonstration reports are separate.

## Use the GUI

Choose **Nav2 point goals** to run the selected navigation stack and actual
goals, rather than stationary capture. Enter selected-world
`X Y heading_deg; X Y heading_deg` destinations. Launch must use Navigation
or the explicit native Stretch nav workflow. The GUI raises the capture
budget to 600 s when this workload is selected; adjust it for the plant's
speed and world. Queue different Launch algorithm selections to compare
their actual traces. No comparison score is synthesized.

The workload waits for real Nav2 and fresh `/odom/ground_truth` in the
selected-world coordinates. It records action UUIDs/results and actual body
pose/velocity, requiring 0.15 m / 5 degrees and one simulated second stopped
at each goal. Output is `workload.json`, `mission-trace.jsonl`, and
`mission-result.json`; the parent checks run/domain/source/spec/trace identity
and successful endpoint errors. Reset invalidates workload results. Resource,
cleanup and mission states remain separate; contacts and swept clearance are
unassessed. Requested seeds are exposed, not claimed simulator-applied.

Choose **Capture only** for telemetry or **External task** for a literal task
command. Only the built-in producer has this measured Nav2 result contract.

Choose an exact robot/map/backend/mode and options in Launch, then open
**Benchmark → Concurrent experiments**. Set capture duration, per-job RSS,
CPU and artifact budgets. **Queue Launch selection** snapshots the current
literal run command and selection. Optional task commands run in that job's
ROS domain after actual readiness. They are executable arguments, without
shell evaluation. Queue more selections, choose **Parallel** 1–4, then **Run
queue**. Start at one on this Jetson; concurrent heavy plants can exceed memory
or CPU budgets. GUI/RViz and hardware joystick are disabled in queued launches; the velocity mux and relay still run, so Nav2 drives Gazebo jobs too (fixed 2026-11-22, [V11](../status/evidence/v11-concurrency-2026-11-22/README.md)).

The queue leases separate ROS domains and Gazebo partitions. Each job has its
own output directory, logs, resource trace, actual ROS telemetry and optional
bag. Startup is bounded; capture begins only after two actual `/clock`
messages, or FCU `/px4/odometry` for PX4. No task command means a stationary
capture, not an implied robot mission. Task exit zero means process completion,
not physical success.

The job seed is applied to Gazebo as `sim_seed:=<seed>` (a command with a
different `sim_seed` is refused). MuJoCo, PyBullet and Isaac publish exact
sensors and take no simulator seed; `run.json` records which case applied
([round](../status/evidence/v11-simulator-seed-2026-12-01/README.md)).

**Cancel owned runs** signals only tracked owned processes/groups. **Reset
selected run** calls its actual domain-scoped `/robot_lab/reset` and saves the
response; unsupported reset fails explicitly. The job then ends with its
workload result invalidated; on December 1 a reset 20 s into a Nav2 workload
returned Bumperbot to spawn on MuJoCo, PyBullet, Gazebo and Isaac
([round](../status/evidence/v11-reset-during-workload-2026-12-01/README.md)).
Closing the GUI cancels its
coordinator. The implementation retains PID birth identities, bounded signal
escalation and a surviving-process/cleanup result. This still needs an actual
simultaneous-plant campaign.

PX4 instance 0 shares MAVLink port 14580: run multiple X500 jobs with
**Parallel=1**. A native instance lease prevents overlap with the main GUI's
PX4 launch. Queued flight logs stay under that job's artifact budget. Automatic
takeoff is not added; an explicit task client must perform the flight workflow.

## CLI specification

A JSON array supplies literal commands. Use a selected generated command in
place of this simple stationary example:

```json
[
  {
    "command": ["ros2", "launch", "robot_lab_bringup", "simulated_robot.launch.py",
      "robot_model:=bumperbot", "simulator:=pybullet", "mode:=display",
      "map_name:=nav_empty", "gui:=false", "start_rviz:=false", "enable_joystick:=false"],
    "duration_s": 30,
    "startup_timeout_s": 300,
    "max_rss_mb": 4096,
    "max_cpu_percent": 800,
    "max_log_mb": 256,
    "readiness_topic": "/clock",
    "selection": {"robot": "bumperbot", "map": "nav_empty", "backend": "pybullet", "mode": "display"},
    "seed": 42,
    "record_bag": false,
    "task_command": []
  }
]
```

Save the specification/output on SSD, source the usual environment and run:

```bash
source scripts/ssd_env.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run robot_lab_benchmark robot-lab-concurrent \
  /workspace/molar/robot_lab_runtime/experiments/jobs.json \
  --output /workspace/molar/robot_lab_runtime/experiments/run-001 --parallel 1
```

## Run

Open **Run / Command & algorithms** and queue a stationary capture from
the GUI or the CLI.

**GUI path:** in Launch, choose an exact robot/map/backend/mode and
options, open **Benchmark → Concurrent experiments**, set capture
duration, per-job RSS, CPU and artifact budgets, then **Queue Launch
selection** and **Run queue**. Startup is bounded and capture begins
only after two actual `/clock` messages, or FCU `/px4/odometry` for
PX4 jobs. Optional task commands run in that job's ROS domain after
readiness; a task exit zero means process completion, not physical
success.

**CLI path:** the same selection as a JSON array (see CLI
specification above); run with

```bash
source scripts/ssd_env.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run robot_lab_benchmark robot-lab-concurrent \
  /workspace/molar/robot_lab_runtime/experiments/jobs.json \
  --output /workspace/molar/robot_lab_runtime/experiments/run-001 \
  --parallel 1
```

Expected outputs are `workload.json`, `mission-trace.jsonl` and
`mission-result.json`, plus per-job logs and telemetry (only
`/odom/ground_truth` if Nav2 is used; stationary captures contain no
robot motion).

Use `readiness_topic: /px4/odometry` for PX4. Duration is limited to 3600 s,
startup to 600 s. CPU is aggregate process CPU, so one full core is approximately
100%; GPU usage remains unavailable. Artifact limits cover the job directory,
including bags/ROS logs and queued PX4 logs. Shared source/model/cache stores
remain outside these per-job artifacts.

## Share a queue and replay a run (experiment manifest)

The GUI queue and `robot-lab-concurrent` read and write one file, the
experiment manifest (`robot_lab.experiment_manifest.v1`, 2026-12-19,
implemented and experimental). It lists the exact jobs (command, workload,
seed, budgets, readiness topic) and the source revision it was written at.

- **GUI → CLI:** queue jobs, then **Save queue manifest…**; the status line
  prints the matching `robot-lab-concurrent` command.
- **CLI → GUI:** **Load manifest / run.json…** adds the file's jobs to the
  queue. Nothing runs until **Run queue**.
- **Replay a finished job:** load its `run.json` (GUI) or pass its
  `run.json` or run folder (CLI). The replay uses the recorded command —
  including the `sim_seed` that was applied — workload, seed and budgets, and
  records `replay_of` in its selection.

```bash
# Write one manifest from a CLI job list or earlier runs, without running it
ros2 run robot_lab_benchmark robot-lab-concurrent \
  /workspace/molar/robot_lab_runtime/experiments/jobs.json \
  --write-manifest /workspace/molar/robot_lab_runtime/experiments/queue.json
# Replay every job of an earlier queue
ros2 run robot_lab_benchmark robot-lab-concurrent \
  /workspace/molar/robot_lab_runtime/experiments/run-001 \
  --output /workspace/molar/robot_lab_runtime/experiments/run-001-replay --parallel 1
```

Fleet and aerial jobs name a saved session file (`session:=`). The manifest
stores its SHA-256 and refuses to load when that file changed or is gone.
A replay repeats the inputs; whether the outcome repeats is a new measurement.

## Read the actual results

`run.json` records base revision, working-tree state/diff digest, coordinator/
recorder hashes, literal workload, selection, requested seed/budgets, actual
capture/process/resource state and cleanup. A requested seed is exposed to the
workload; simulator-specific application still requires its own explicit contract.

`telemetry.jsonl` contains actual clock, joint, scan and body/FCU position
messages. `telemetry-summary.json` has topic counts, clock-based real-time
factor when available and measured trace distances. FCU estimates stay
separate from independent `/px4/odometry_truth`. Scan range is not robot
footprint clearance. Contact counts, footprint clearance and mission result
remain null until an actual dedicated producer measures them. Reset can create
pose jumps in a trace; use the saved reset events when evaluating movement.
Do not present raw trace distance as a qualified route metric without review.

For fair comparisons, implement explicit workload success, simulator seed,
matched input and independent geometry/contact contracts. Then validate two
plants, failed startup, overload, scoped Stop/reset and orphan cleanup. Use
[the implementation handoff](../status/implementation-2026-10-09.md) and
[robot readiness](../AI_ROBOT_READINESS_GUIDE.md); the queue does not replace
the physical acceptance criteria.
