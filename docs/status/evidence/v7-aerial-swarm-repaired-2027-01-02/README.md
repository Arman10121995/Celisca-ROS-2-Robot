# Flights of three and four drones without the discovery flood (V7/R10.3, January 2, 2027)

The [first round](../v7-aerial-swarm-2027-01-02/README.md) was stopped after
three flights, when the cause of its failures was found. This round repeats it
with the repair.

## Fault

PX4's Gazebo server configuration loads `GstCameraSystem`, which sends a
camera's picture as a UDP video stream. In a world without a camera it asks
Gazebo transport for the topic list on every physics step. Each request goes to
every process on the host, and each answers with all its topics.
With three drones that was about 18,000 packets per second, on four network
interfaces, and 34,000 dropped UDP packets in 5 s. The processes that read one
topic each used 20-32 % of a core to sort them.

Inertial samples then reached PX4 late. PX4 reported `Accel #0 fail: TIMEOUT!`,
its height estimate jumped, and a drone dropped by about 1 m; or the checks
before takeoff never passed. PX4 has the same fault on record as
[issue 29456](https://github.com/PX4/PX4-Autopilot/issues/29456). The fix there is newer
than the PX4 version installed here.

## Repair

`prepare_server_config` in
[px4_sitl_runtime.py](../../../../src/robot_lab_adapter/robot_lab_adapter/px4_sitl_runtime.py)
writes the session's own copy of the server configuration without that plugin.
Single drones and groups both use it. The PX4 checkout is unchanged. Nothing in the lab
reads the plugin's video stream; camera images come from Gazebo topics.

## Rules, fixed before the round

The flight, its steps and its limits are those of the first round, unchanged.
Each group size flies three times and every flight counts. A group size is
qualified on this map if all three pass.

Two measurements tell whether the repair works as explained:

| Measurement | First round | Expected now |
|---|---|---|
| Discovery packets while flying ([discovery_rate.py](discovery_rate.py)) | about 18,000 per second | below 1,000 per second |
| `Accel #0 fail: TIMEOUT!` per minute and drone ([sensor_gaps.py](sensor_gaps.py)) | 1.59, 1.60 and 3.98 | below 1.59 in every flight |

If the packets are gone and the timeouts stay, the flood was not the only cause,
and the next one has to be found.

Run with [run_all.sh](run_all.sh).

## Results

Pending.
