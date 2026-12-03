# V9: wheel-odometry faults on Gazebo (December 3, 2026)

**Status: implemented, experimental. Gazebo now takes wheel-odometry
faults, and both wheel strata passed 3/3.** The protocol is the
[December 1 odometry round](../v9-odom-imu-faults-2026-12-01/README.md):
- Bumperbot's `nav_obstacle` mission (detour, cancel, resume A, near-obstacle
  goal B), judged by truth;
- goal seeds 1–3, with the health monitor recording;
- revision c6976b8a plus the change below.

## The change

On MuJoCo, PyBullet and Isaac, `wheel_odometry` is a ROS node the launch
can remap. On Gazebo, the wheel odometry comes from the diff-drive controller,
which runs inside the simulator's ros2_control plugin. The bridge does not
carry it, so the Gazebo launch refused the wheel scenarios ("not bridged
sensor topics").

- `sensor_fault_relay.py` reads the controller names from the plugin's
  parameters file (`ros2_control_controllers`). It picks the relayed topics
  that a controller publishes (`/<controller>/...`, `controller_remappings`),
  and adds them to the plugin as `<ros><remapping>` (`remap_ros2_control`).
- `gazebo.launch.py` applies this to the spawned description. The bridge
  check now accepts controller topics and still refuses any other unbridged
  output.
- Live check: `/robot_lab_controller/odom_clean` has one publisher, the
  controller, and `/robot_lab_controller/odom` has one, the relay. No run
  logged an incompatible-QoS warning.

## Results

| Condition | Fault (simulation time 20–60 s) | Missions passed | Resume A time (wall) | Goal errors by truth (A / B) |
|---|---|---|---|---|
| clean ([12-01](../v9-gazebo-isaac-faults-2026-12-01/README.md)) | — | 3/3 | 22.5, 25.7, 25.7 s | ≤ 0.10 / ≤ 0.15 m |
| wheel-bias | linear velocity +0.1 m/s on each axis | **3/3** | 52.6, 62.6, 64.5 s | 0.068, 0.071, 0.032 / 0.076, 0.141, 0.160 m |
| wheel-dropout | 90 % of messages dropped | **3/3** | 22.3, 27.5, 26.0 s | 0.091, 0.041, 0.035 / 0.115, 0.100, 0.143 m |

Values are for seeds 1, 2 and 3. No launch log has a spin, back-up or wait.
The relay traces confirm the faults: each dropout run dropped 90.1 % of
in-window messages, and the bias runs dropped none.

- **Wheel bias costs 30–42 s on resume A**, as it did on MuJoCo (+26–52 s).
  The goals stay within 0.16 m, and every health score at a result was at
  least 0.95.
- **Wheel dropout has no measurable effect**, as on MuJoCo and PyBullet:
  the EKF still has the IMU.

The wheel strata now ran on all backends except Isaac, whose wheel
odometry comes from the same `wheel_odometry` node as on MuJoCo and
PyBullet.

## Limit

The host may not have been quiet. Another agent's Gazebo Harmonic F100 work
wrote `robot_lab_runtime/gazebo_harmonic` at 07:05–07:11, while runs 2–5
were in progress (06:57–07:14), and it committed three F100 changes at
07:08–07:14. Whether it held the physics lock is not recorded. All six runs
passed, so any overlap made the conditions harder, not easier.

## Reproduce

```bash
docs/status/evidence/v9-gazebo-wheel-faults-2026-12-03/run_round.sh
python3 docs/status/evidence/v9-gazebo-wheel-faults-2026-12-03/summarize.py <run dir>
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-gazebo-wheel-faults-20261203`. The relays'
per-message traces are under `robot_lab_runtime/sensor_faults/`. Hashes for
both are in `runtime-sha256.txt`. The seed 1 wheel-bias run was the smoke
run, kept as the round's first result.
