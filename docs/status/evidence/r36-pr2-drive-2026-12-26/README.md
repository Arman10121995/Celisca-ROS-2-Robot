# PR2 on its driven casters (R3.6)

**State on December 26, 2026: the robot is installed. The rounds below are
queued and have not run yet.**

`asset_pr2_drive` drives the Willow Garage PR2. Each of its four casters turns
about a vertical axis and carries two driven wheels, so the base moves in any
direction. `asset_pr2` stays installed as the variant with a fixed base.

## What comes from the source and what the lab added

| Part | Source | Added by the lab |
|---|---|---|
| Model | `ankurhanda/robot-assets`, pinned revision `24b61c71`. The repository states no license | transmissions, safety controllers and calibration entries removed |
| Casters | 6.5 N·m steering and 7 N·m per wheel | speed caps 0.3 m/s and 0.4 rad/s, 0.25 m/s² and 0.4 rad/s² |
| Shoulder lift | 30 N·m motor | 80 N·m, see below |
| Other joints | position ranges, torque and speed limits | lab position servos; forearm and wrist rolls take a speed |
| Sensors | link positions | 360° lidar at the base laser, IMU, head depth camera |

**Shoulder lift.** On the real PR2 a spring mechanism carries the weight of
each arm. The source model does not contain it. There the arm weighs up to
49 N·m at the shoulder, more than the 30 N·m motor in 63 % of the arm postures
sampled. The driven variant adds 50 N·m for the spring. The fixed variant keeps
the source limit and starts with folded arms, which it can hold.

**Casters.** The caster axis passes midway between its two wheels. To steer,
the two wheels turn at different speeds and roll around that axis instead of
scrubbing on the floor. A change of direction by 90° takes up to 0.8 s, and the
robot waits for it.

**Spawn height on PyBullet.** Building this robot showed a fault that affected
others too. The spawner lifted a robot by the lowest corner of its link boxes,
and these boxes can be much larger than the link. The PR2 would have dropped
23 cm at every start, TIAGo 10 cm, EVE R3 5 cm and Stretch 3 2 cm. The spawner
now measures the lowest point itself. TIAGo and Stretch 3 rounds before this
date started with that drop.

## Checked so far

- Both spawners build the model, and its mass matches the source (265.04 kg).
- Unit tests cover the caster drive and the model preparation.
- With folded arms the robot stays within 0.36 m ahead and 0.45 m to each side.

No simulation has run yet.

## Predeclared rounds

`run_screens.sh` runs these on MuJoCo, PyBullet and Isaac. Every run counts.

1. `pr2_probe.py` (MuJoCo and PyBullet): drive forward, back, sideways,
   diagonally and in a curve, then drive with the arms out and the torso
   raised. It is stepped by hand, so host load has no effect.
2. Arm screen: each joint moves and returns, Stop holds it, and a lost
   heartbeat holds it.
3. Drive check on `nav_empty` at 60 % of the standard speeds with a sideways
   phase at 0.3 m/s.
4. Three missions on `nav_obstacle`, seeds 1 to 3, robot radius 0.58 m.
   A goal passes with a true error of 0.25 m or less.
