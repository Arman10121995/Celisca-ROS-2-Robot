# I17/V7: MOLAR's Open-RMF lift ride with a fleet peer (December 7, 2026)

**Status: measured. MOLAR completed the Open-RMF lift round trip L0 → L1 →
L0 2/2 in a mixed fleet with a Bumperbot (`bravo`). The Bumperbot was ready
and parked, and stayed in place.**

## Protocol

- **Session** (`session.yaml`): `fleet_facility` (Gazebo), MOLAR at
  (1.5, 0) on L0 and the Bumperbot `bravo` parked at (−2.0, 1.0) on L0, 1.9 m
  from the nearest wall and behind MOLAR's route to the lift.
  - Both are fleet members with their own controllers, Nav2 and AMCL.
  - Both are registered with the Open-RMF fleet adapter (`rmf.robots` =
    `molar`, `bravo`).
- **Probe.** The November 20 RMF round trip (`roundtrip.py`): two patrols
  for MOLAR, each arrival judged by the measured Gazebo pose, zero rates
  and the active floor map.
- **Peer.** The peer's truth pose is recorded from the fleet state
  throughout. Its truth age was under 0.01 s; it was ready on L0 and idle.

## Results

| Run | L1 arrival | L0 arrival | Peer truth samples | Peer displacement |
|---|---|---|---|---|
| peer-1 | 126.6 s, 0.071 m | 248.9 s, 0.061 m | 750 | 0.000 m |
| peer-2 | 127.0 s, 0.068 m | 246.2 s, 0.067 m | 745 | 0.000 m |

- **Distances** are from the exit target at (2.10, 0).
- **Timing.** With the peer in the session, the trip took about 15–30 s
  longer than alone (L1 111–113 s, L0 217–220 s).

## Limits

- **The peer stays parked.** Two robots using the lift in turn, or a peer
  crossing MOLAR's path, was not run.
- **Scope.** Gazebo only, two runs.

## Files

- `peer-*-mission.json`: the probe's results.
- `session.yaml`, `run_case.sh`, `run_round.sh`: the protocol.
- `runtime-sha256.txt`: hashes of the launch and probe logs and traces in
  `robot_lab_runtime/v7-molar-fleet-peer-20261207`.
