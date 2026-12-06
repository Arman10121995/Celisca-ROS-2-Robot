# Seeded sensor faults on live topics

`sensor_fault_relay` puts repeatable faults on a robot's live sensor
streams, so a baseline run and a degraded run can share the same task, map
and budgets. Truth topics are never faulted.

## Run

Write a scenario:

```yaml
seed: 7
relays:
- input: /scan_clean          # where the bridge now publishes the clean scan
  output: /scan               # what AMCL, SLAM and Nav2 read
  type: LaserScan             # LaserScan, Imu, Odometry or Image (32FC1 depth or 8-bit colour)
  faults:
  - {kind: noise, std: 0.02, start_s: 20}          # active from 20 s of simulation time
  - {kind: occlusion, fraction: 0.25, start_s: 40, end_s: 60}
  - {kind: dropout, probability: 0.05}
  - {kind: delay, seconds: 0.2}
- input: /imu/out_clean
  output: /imu/out
  type: Imu
  faults:
  - {kind: drift, rate: 0.002, start_s: 30}
```

Start a Gazebo session with it:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py simulator:=gazebo \
  robot_model:=bumperbot map_name:=nav_obstacle sensor_faults:=/path/scenario.yaml
```

For each relay, the launch moves the sensor to the relay input (`/scan`
becomes `/scan_clean`) and starts the relay on the original name. Gazebo
renames the bridge's ROS topic. MuJoCo, PyBullet and Isaac remap their own
sensor publishers. Every consumer then sees the faulted data without any
change to its configuration. `simulator:=mujoco` (or `pybullet`, `isaac`)
takes the same argument.

Wheel odometry follows the same rule. On MuJoCo, PyBullet and Isaac the EKF
reads the simulator's exact `/odom/ground_truth` by default, and the relay
refuses truth topics. To fault wheel odometry, add `odometry_source:=wheels`
and relay `/robot_lab_controller/odom`; the launch then moves the
`wheel_odometry` node's publisher to the relay input. On Gazebo the EKF
already reads the diff-drive controller's `/robot_lab_controller/odom`. That
controller runs inside Gazebo's ros2_control plugin, so the launch gives the
plugin a `<ros><remapping>` to the relay input; the same scenario file works
on all four simulators ([Gazebo wheel round](../status/evidence/v9-gazebo-wheel-faults-2026-12-03/README.md)).

The relay subscribes best-effort and publishes reliable, so both best-effort
consumers (AMCL, costmaps) and reliable ones (the IMU republisher that feeds
the EKF) receive the faulted stream. Before December 1 it published
best-effort, and reliable consumers received nothing.

MuJoCo, PyBullet and Isaac publish exact sensors, so this relay is their
seeded disturbance source in this adapter. Gazebo adds its own noise models.
`sim_seed:=<n>` seeds its shared random generator before world sensor systems
configure ([measurement](../status/evidence/r7-simulator-seed-2026-11-14/README.md)).
Repeatability is measured for the named single-IMU fixture; sensor ordering,
thread scheduling and other random sources can change a larger world's stream.
It is not a guarantee of identical whole-robot trajectories.

Native-MJCF MuJoCo robots use the relay too. Every relay needs unique absolute
ROS input/output names. Duplicate routes, input/output intersections (including
feedback chains), malformed names and truth-topic routes are refused before
launch. The backend publisher moves to `input`; consumers keep `output`.

`amcl_recovery:=true` turns on AMCL's random-particle recovery. It did not
help under a gyro bias ([round](../status/evidence/v9-amcl-recovery-2026-12-01/README.md))
and is off by default.

`localization_health:=true` starts a monitor that publishes the scan-to-map
agreement at the localization estimate on `/localization/health`; the
mission checker records it with every goal result, and the GUI's Live Monitor
shows it in a Localization health card (OK / DEGRADED with the score). A score
below 0.6 flags a likely wrong estimate (or a faulted scan) without using truth
([round](../status/evidence/v9-localization-health-2026-12-01/README.md)).
In walled worlds it flagged 9 of 11 goals Nav2 reported reached while truth
disagreed; in open rooms (simple_office, the warehouses) its Gazebo scores were
low even when well localized, so do not rely on it there
([Gazebo/Isaac round](../status/evidence/v9-gazebo-isaac-faults-2026-12-01/README.md)).

`localization_relocalize:=true` (opt-in; it implies `localization_health`)
lets the monitor correct AMCL. After the score has been below 0.8
(`relocalize_below`; the health verdict stays 0.6) for 1 s, it
searches 1 m around the estimate at every heading for the pose where the
scan fits the map best (about 0.17 s). It sends that pose to AMCL on
`/initialpose` only if:
- the fit reaches 0.8 and beats the estimate's by 0.25;
- the move is at most 0.3 m plus 0.3 × the distance travelled since the
  score was last healthy. A faulted scan makes the score collapse without
  travel, so its "better" poses are refused.

The accepted pose is carried along odometry from the scan to the newest
odom→base transform, and stamped there. When AMCL cannot look up odometry at
a message's stamp, it applies the pose without the motion since then. During
a recovery spin that once turned a good correction into a 43° error. No
search runs while the robot turns faster than 0.4 rad/s
(`relocalize_max_turn_rate`). On `nav_maze` and `small_house` the gyro-bias
cells then passed 12/12 ([round](../status/evidence/v9-relocalize-maps-2026-12-06/README.md)).

Over the four backends it turned the gyro-bias cells from 3/12 to 11/12
and left clean runs untouched ([round](../status/evidence/v9-relocalize-trigger-2026-12-03/README.md)).
Under a constant gyro bias about 11° still builds up between attempts. Under a scan fault it waits until the scan is
clean again. The health message's `relocalization` field lists attempts and
accepted corrections ([round](../status/evidence/v9-relocalization-2026-12-03/README.md)).

## Faults

| Kind | Parameters | Effect |
|---|---|---|
| `noise` | `std` | Gaussian noise on every value |
| `bias` | `value` | A constant offset |
| `drift` | `rate` | An offset growing at `rate` per second since the window opened |
| `delay` | `seconds` | The message is released late, with its original stamp (simulation clock) |
| `dropout` | `probability` | The whole message is dropped |
| `occlusion` | `fraction` | A contiguous sector of scan rays (no return), a band of image rows (NaN depth / black), or the first components of a vector |
| `outlier` | `probability`, `scale` | Values multiplied by `scale` |

Every fault accepts `start_s` and `end_s` in seconds of simulation time
since the relay saw its first clock. Each fault has its own generator,
seeded by the scenario seed, the relay index and the fault index. It
advances once per message, so the same input sequence and seeds give
identical output.

The relay writes every message's outcome (dropped, release time, an output
digest and which faults acted) to
`$ROBOT_LAB_RUNTIME_ROOT/sensor_faults/<sanitized-robot>-<pid>-<uuid>.jsonl`.
Each launch has its own writer, including two instances in one process. Comparing two
traces checks that a degraded run repeats.

## Limits

- Smoke-run on Gazebo and MuJoCo (+0.5 m scan bias seen on `/scan`).
  PyBullet and Isaac use the same remapping but have not been run.
- Faults apply to the message values only. A physical effect such as glare
  or motion blur is not modelled.
- Recovery-time measurements are validation work (V9). The relay has unit
  tests only so far.
