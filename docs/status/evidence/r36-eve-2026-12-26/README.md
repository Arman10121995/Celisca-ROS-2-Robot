# EVE R3 on lab servos (R3.6)

**State on December 31, 2026: EVE drives, navigates and moves its arms on MuJoCo,
PyBullet and Isaac. On Isaac it needs 240 instead of 60 physics steps per second,
which makes that simulator slow: about a fifth of real time in the drive check.**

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

The drive and mission reports are in [results](results/).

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
counts as failed. It moved at 1.33 m/s when told to do 0.16 m/s. The support matrix
now rejects a drive that is more than 1.5 times too fast.

## Results of the repeat (December 27)

Reports are in [repeat](repeat/).

**Arm screens: both pass.** On MuJoCo and on PyBullet all 19 joints moved,
returned and held, with final errors of 0.0001 rad. The criteria did not
change. The single-step speed check was therefore the cause of the failed
moves. `j_ankle_x` on PyBullet passes now too.

**Isaac: the cause is the friction of the wrong parts.** `isaac_stability.py`
held EVE still for 10 s under nine settings, without any command:

| Setting | Tilt (rad) | Turn (rad) | Moved (m) |
|---|---|---|---|
| Unchanged, both runs | 0.898 | 9.61 | 7.10 |
| Without PhysX gravity compensation | 0.0016 | 0.191 | 0.096 |
| Rotor inertia on the arms | 2.93 | 7.93 | 7.25 |
| 32 position, 8 velocity iterations | 2.39 | 3.45 | 6.99 |
| Rotor inertia and more iterations | 2.39 | 2.28 | 7.17 |
| No gravity compensation, more iterations | 0.0017 | 0.264 | 0.073 |
| Physics at 240 Hz | 0.0021 | 0.272 | 0.349 |
| **Without the source friction values** | 0.0029 | **0.0011** | **0.0014** |

EVE's rear ball belongs to the base and has no friction, so that it can slide.
Isaac nests each link inside its parent, and the friction was matched by the
name of any parent. The wheels and the torso have no value of their own, so
they took the base's zero. The robot stood on two wheels without grip. Isaac's
log confirms it: five colliders got the base's friction, and the base has two.

A value now applies to its own link and to links fixed to it, and stops at
moving joints (`_apply_source_link_friction` in `isaac_runtime.py`, covered by
tests). My first version stopped at every link; TIAGo keeps some colliders on
fixed links and did not start with it. No EVE run used that version. A check of
all 16 robots with source friction finds a collider for every value. Besides
EVE only TIAGo changes, on its lift and its head.

## Isaac round after the friction correction

`run_isaac_repeat.sh` builds the correction and runs EVE on Isaac only. These
marks were set before the run, and every run counts:

1. Standing still for 10 s without a command: tilt at most 0.01 rad, turn at
   most 0.02 rad, movement at most 0.02 m.
2. Arm screen, drive check at 40 % speed, and `nav_obstacle` seeds 1 to 3 with
   the criteria of the first round (goal error 0.25 m or less).

**Result (December 27, revision `b6d5c871`): not passed.** Reports are in
[repeat-isaac](repeat-isaac/).

| Check | Measured | Mark | Result |
|---|---|---|---|
| Standing, tilt | 0.0008 rad | 0.01 rad | pass |
| Standing, turn | 0.164 rad | 0.02 rad | **fail** |
| Standing, movement | 0.032 m | 0.02 m | **fail** |
| Arm screen | stopped at `j_knee_y`: `j_ankle_x` left its range | all 19 joints | **fail** |
| Drive, straight | 0.065 m/s of 0.16 m/s | 0.08 m/s | **fail** |
| Drive, spin | 0.35 rad/s of 1.0 rad/s | | **fail** |
| `nav_obstacle`, seeds 1 to 3 | every goal aborted, errors 4.4 to 9.9 m | 0.25 m | **0/3** |

The robot stays upright now, so the friction correction works. It still turns
by itself, and it kept moving at 0.13 m/s after the stop command.

## Solver comparison

A likely cause is that the contact solver does not converge at 60 steps per
second. The robot is heavy and stands on three contacts.
[run_isaac_solver.sh](run_isaac_solver.sh) lets EVE stand for 10 s under seven
settings: unchanged, more iterations, 120 and 240 Hz, both together, and
without the gravity compensation. The marks for standing still stay the same.
A setting is used only if it meets all three.

**Result (December 31, [measurements](solver-isaac/)): 240 Hz meets all three.**

| Setting | Tilt (rad) | Turn (rad) | Movement (m) | All marks met |
|---|---|---|---|---|
| Mark | 0.01 | 0.02 | 0.02 | |
| Unchanged, 60 Hz | 0.001 | 0.164 | 0.032 | no |
| More iterations | 0.025 | 0.709 | 0.574 | no |
| Without gravity compensation | 0.001 | 0.044 | 0.062 | no |
| 120 Hz | 0.001 | 0.047 | 0.021 | no |
| **240 Hz** | 0.002 | 0.014 | 0.015 | **yes** |
| 120 Hz, more iterations | 0.002 | 0.026 | 0.009 | no |
| 240 Hz, more iterations | 0.002 | 0.013 | 0.015 | yes |

I take 240 Hz alone, because the extra iterations gain nothing there. EVE gets it
as `isaac_physics_rate` in its lab settings; other robots keep their rate. Four
times as many steps cost computing time (measured below).

The change is [eve_rate.patch](eve_rate.patch).
[run_isaac_240hz.sh](run_isaac_240hz.sh) applies it and repeats the arm screen,
the drive check and the three missions with the marks of the December 27 round.

## Isaac at 240 Hz (December 31): all checks passed

| Check | Measured | Mark | Result |
|---|---|---|---|
| Arm screen | 19 of 19 joints; Stop and lost heartbeat held | all 19 | pass |
| Drive, straight | 0.161 m/s of 0.16 m/s | 0.08 m/s | pass |
| Drive, spin | 0.385 rad/s of 1.0 rad/s | | same as MuJoCo and PyBullet; the lab cap is 0.4 rad/s |
| After the stop command | 0.001 m/s | | stands still |
| `nav_obstacle`, seeds 1 to 3 | goal errors 0.042 to 0.096 m, stops within 0.17 s | 0.25 m | **3/3** |

The [reports](isaac-240hz/) and the [revision](isaac-240hz/revision.txt) are
included. The round ran with the patch before it was committed as `a6c2688c`.

**Cost.** Three simulated seconds of driving took 15.8 s, about 0.19 times real
time. At 60 Hz they took 4.9 s, 0.61 times real time. MuJoCo or PyBullet are the
better choice when Isaac is not needed.
