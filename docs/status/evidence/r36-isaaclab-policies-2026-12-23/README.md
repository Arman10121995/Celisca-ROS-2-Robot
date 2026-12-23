# Spot and ANYmal B/C with NVIDIA's Isaac Lab policies (R3.6, 2026-12-23)

Claude. Implemented, experimental. MuJoCo only, Display mode, flat empty world.

Three Menagerie quadrupeds walk. The originals stay display-only; each robot
here is a second profile of the same family.

| Profile | Robot |
|---|---|
| `policy_isaaclab_spot` | Boston Dynamics Spot |
| `policy_isaaclab_anymal_b` | ANYbotics ANYmal B |
| `policy_isaaclab_anymal_c` | ANYbotics ANYmal C |

NVIDIA publishes one flat-ground velocity policy per robot, trained in PhysX on
its own USD model. Here they run on the Menagerie models
(`robot_lab_mujoco.isaaclab_policy`) with the actuator model of the training:
NVIDIA's ANYdrive network for ANYmal, and a PD law with an angle-dependent
knee limit for Spot.

**The policies observe the simulator's true base velocity.** A real robot has
to estimate it, so these walks say nothing about hardware.

**Licence:** the Isaac Lab code is BSD-3-Clause. The checkpoints and the
actuator network come from NVIDIA's public asset bucket without a licence file
of their own. The lab downloads them by checksum and does not redistribute them.

## Walking screen

The screen of [2026-11-15](../r36-vendor-controllers-2026-11-15/README.md):
commands go through the operator input path (`/key_vel`), and motion is the
true root pose. Three rounds per robot, 9 runs. No run fell or raised a fault.
The rounds of each robot are identical to the centimetre, so they are not
independent samples.

Distance is along the robot's heading at the start of the phase.

| Robot | Before any command (3 s) | Forward 0.12 m/s (0.72 m) | Reverse (−0.72 m) | Turn 0.25 rad/s (1.5 rad) |
|---|---:|---:|---:|---:|
| ANYmal C | 0.03 m | 0.65 m | −0.50 m | 0.53 rad |
| ANYmal B | −0.10 m | 0.37 m | −0.15 m | **0.18 rad** |
| Spot | −0.12 m | **0.12 m** | −0.37 m | 1.54 rad |

Spot also turned 0.25 rad before any command, turned 0.41 rad while reversing,
and moved 0.53 m backwards during the turn.

The ANYmals spawn facing −x, because the Menagerie models do.
`python3 table.py` prints every phase of every round.

## Speed tracking

`track_native.py` runs the same controllers without ROS: 2 s at zero command,
then 10 s of one command. Values are means over the last 5 s. 33 runs, no
falls ([data](results/tracking.txt)).

| Command | Spot | ANYmal B | ANYmal C |
|---|---:|---:|---:|
| forward 0.12 m/s | **0.00** | 0.06 | 0.11 |
| forward 0.25 m/s | 0.22 | 0.18 | 0.23 |
| forward 0.5 m/s | 0.42 | 0.43 | 0.47 |
| forward 1.0 m/s | 0.96 | 0.89 | 0.93 |
| reverse 0.25 m/s | −0.22 | −0.23 | −0.21 |
| left 0.2 m/s | **0.00** | 0.10 | 0.18 |
| right 0.2 m/s | **0.00** | −0.10 | −0.17 |
| turn left 0.4 rad/s | 0.40 | **0.04** | 0.24 |
| turn right 0.4 rad/s | −0.14 | **0.00** | −0.20 |
| 0.5 m/s with 0.5 rad/s | 0.49, 0.47 | 0.44, 0.42 | 0.48, 0.37 |

- **ANYmal C** is the most usable of the three.
- **Spot** ignores slow and sideways commands. It also turns left by itself, at
  0.06 to 0.13 rad/s, while it walks straight.
- **ANYmal B** hardly turns on the spot. It turns well while walking.

## Firm feet

With Menagerie's feet, ANYmal B and Spot walked with their shins on the floor.
Menagerie gives those feet a very soft contact (`solimp` starting at 0.015),
and they sank about 2 cm. The training used rigid contact. With MuJoCo's
default contact the feet lift, and shin contact drops from about 100 % of the
time to about 0 %. The profiles therefore use the default contact.
`compare_foot_contact.py` was the probe for this. Its "source" case now loads
the changed models, so it no longer shows the soft feet.

ANYmal B still stands low, with a base height of 0.28 m. That is how the
policy was trained: it asks for bent knees and spread hips, and NVIDIA's own
picture of the task shows the same stance.

Other lab changes, recorded in each profile's `locomotion.yaml`:

- The position actuators become torque motors driven by the training's
  actuator model. Joint damping and friction stay as in the source.
- The selected world owns the floor and lights.
- Commands are limited to a narrower range than in training. A command
  watchdog (0.5 s) and a latched fall stop are added.

Every file carries a sha256, and the controller refuses a changed one.

## Not done

- **Cassie:** NVIDIA also publishes a Cassie policy. It drives the tarsus
  joints directly, but on the real robot and in Menagerie those are moved by
  passive springs, so the policy does not fit the model.
- Walls, terrain, pushes, SLAM and Nav2: not tested.
- Other simulators: the controller needs these MuJoCo models.
- Raw logs: `/workspace/molar/robot_lab_runtime/r36-isaaclab-policies-20261223/`.
