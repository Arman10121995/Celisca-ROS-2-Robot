# EVE R3 on lab servos (R3.6)

**State on December 26, 2026: EVE drives and navigates on MuJoCo and PyBullet.
Both arm screens failed. On Isaac it does not even stand still, so it is not
usable there. A repeat is queued.**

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

## Results of the first round (December 26)

| Check | MuJoCo | PyBullet | Isaac |
|---|---|---|---|
| Hand-stepped probe | pass, tilt at most 0.004 rad | pass | not run |
| Arm screen | **fail**, 10 of 19 joints passed | **fail**, 18 of 19 passed | **fail**, timed out |
| Drive check | pass | pass | **fail**, see below |
| `nav_obstacle`, seeds 1 to 3 | 3/3, errors 0.03 to 0.12 m | 3/3, errors 0.01 to 0.14 m | **0/3**, errors up to 10.3 m |

**MuJoCo arm screen.** The nine failed moves stopped part of the way, at a
different place each time. The likely cause is the rule that stops the arm
while the base moves. It looked at the speed of a single physics step, and one
short peak cancelled the move for good. The three simulators now measure base
motion over 0.25 s (`BaseMotionWindow`). The limits did not change. The repeat
will show whether this was the cause.

**PyBullet arm screen.** `j_ankle_x` can only move 0.01 rad either way. The
move ended before the screen could see the interlock working. The joint stays
recorded as failed.

**Isaac.** The robot is thrown about from the start, before any command. Its
base bounces up to 6 cm and it falls over after about 9 s. The drive script
returned success, but the motion it recorded is meaningless, so the check
counts as failed.

## Repeat (queued)

`run_repeat.sh` runs two things:

1. `isaac_stability.py` holds EVE still in Isaac for 10 s under nine settings:
   unchanged (twice), without PhysX gravity compensation, with rotor inertia on
   the arms, with 32 position and 8 velocity solver iterations, two
   combinations, at 240 Hz, and without the frictionless rear ball. This looks
   for the cause. It has no pass mark.
2. The MuJoCo and PyBullet arm screens, with unchanged criteria.
