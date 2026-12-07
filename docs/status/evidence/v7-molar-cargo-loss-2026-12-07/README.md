# I17/V7: losing MOLAR's cargo while it drives (December 7, 2026)

**Status: measured. With the box moved off the deck while MOLAR drove, the
fleet latched its cargo fault and stopped the robot 3/3.**

| Measure | Result |
|---|---|
| Cargo fault latched | 0.61–0.86 s after the loss |
| Truth speed below 0.03 m/s | 1.01–1.24 s after the loss |
| Travel after the loss | at most 0.067 m |
| Robot after the fault | did not move again for 20 s |

## What was open

The November 20 cargo work added a retention check to the fleet controller
([receipt](../r11-molar-fleet-cargo-2026-11-20/README.md)). After the box
has been seen retained, losing retention latches a fleet Stop and sends a
facility all-stop. The intentional loss had not been run.

## Protocol

`cargo_loss_probe.py` runs against the November 20 cargo session:
`fleet_facility`, one MOLAR and a loose 0.5 kg box on the stowed deck
(Gazebo, Open-RMF).

1. It enables RMF and sends MOLAR on the L1 patrol.
2. Once the box is retained and MOLAR has moved for 10 s, it moves the box
   to the floor 1.2 m beside the robot. It uses Gazebo's own
   `/world/fleet_facility/set_pose` service, which returned `data: true`.
   No controller interface is used.
3. It watches the fleet state for 20 s.

**Pass criteria:**
- the fault latches within 2 s;
- MOLAR's truth speed falls below 0.03 m/s within 5 s;
- MOLAR moves less than 0.3 m after the loss;
- MOLAR does not move above 0.03 m/s again.

One lock hold per run, ROS domain 117, a fresh Gazebo partition per run.

## Results

| Run | Fault after | Stopped after | Travel after the loss | Moved again | Mode at the end |
|---|---|---|---|---|---|
| loss-1 | 0.84 s | 1.24 s | 0.066 m | no | idle |
| loss-2 | 0.86 s | 1.07 s | 0.067 m | no | idle |
| loss-3 | 0.61 s | 1.01 s | 0.055 m | no | idle |

Each fault read: "molar cargo hold: Box outside deck support envelope;
restart after checking the deck".

## Limits

- **Low speed at the loss.** The loss came during the slow approach to the
  car, at 0.034–0.037 m/s. A loss at full speed, or during the lift ride,
  was not run.
- **Scope.** One robot, Gazebo only, and the box moved by the simulator.
  A box that slides off under acceleration was not tested.

## Files

- `loss-*-result.json`: the probe's results.
- `cargo_loss_probe.py`, `run_case.sh`, `run_round.sh`: the protocol.
- `runtime-sha256.txt`: hashes of the launch and probe logs and traces in
  `robot_lab_runtime/v7-molar-cargo-loss-20261207`.
