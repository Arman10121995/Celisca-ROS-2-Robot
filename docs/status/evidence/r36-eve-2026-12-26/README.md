# EVE R3 on lab servos (R3.6)

**State on December 26, 2026: the robot is installed. The rounds below are
queued and have not run yet.**

`asset_halodi_eve_r3_drive` drives the Halodi EVE R3 wheeled humanoid. EVE
stands on two driven wheels and a rear ball, so it does not balance and needs
no balance controller. An earlier note in the roadmap called it a balancing
robot. That was wrong.

## What comes from the source and what the lab added

| Part | Source | Added by the lab |
|---|---|---|
| Model | Halodi's URDF, Apache-2.0, pinned revision `ba9e7c8c` | the tree starts at the drive base instead of the pelvis; link poses do not change |
| Joint limits | position ranges | motor torque and speed, because the source gives −1 for both |
| Leg | all six joints | one lift channel: hip and ankle pitch follow the knee at −0.5, the two roll joints hold zero |
| Collisions | wheels and rear ball | one box for the base and one for the torso; leg, arms and head have none |
| Hands | separate vendor packages | not installed; the arms end at the palms |
| Sensors | IMU and head camera poses | a 360° lidar above the base front |

The leg is one channel because the robot can tip. On the source model, a hip
pitch of 0.9 rad with both arms forward puts the centre of mass 2.8 cm in
front of the wheel axle, where nothing supports it. With the coupled lift it
stays at least 4.9 cm behind the axle in every arm posture sampled.

## Predeclared rounds

`run_screens.sh` runs these on MuJoCo, PyBullet and Isaac. Every run counts.

1. `eve_probe.py` (MuJoCo and PyBullet): drive, turn, arms forward, lowest
   posture and twist, stepped by hand so that host load has no effect.
2. Arm screen: each joint moves and returns, Stop holds it, and a lost
   heartbeat holds it.
3. Drive check on `nav_empty` at 40 % of the standard speeds, because the
   lab cap is 0.2 m/s.
4. Three missions on `nav_obstacle`, seeds 1 to 3, robot radius 0.58 m.
   A goal passes with a true error of 0.25 m or less.
