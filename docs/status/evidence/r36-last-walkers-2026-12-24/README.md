# Barkour v0 and vB, ROBOTIS OP3 and ToddlerBot walk (R3.6, 2026-12-24)

Claude. Implemented, experimental. MuJoCo only, Display mode, flat empty world.

Four more Menagerie robots walk. The originals stay display-only; each robot
here is a second profile of the same family.

| Profile | Robot | Policy |
|---|---|---|
| `policy_lab_barkour_v0` | Google Barkour v0 | trained in this lab, 36.9 million steps |
| `policy_lab_barkour_vb` | Google Barkour vB | trained in this lab, 36.9 million steps |
| `policy_lab_op3` | ROBOTIS OP3 | trained in this lab, 18.4 million steps |
| `policy_toddlerbot_2xc` | ToddlerBot 2XC | published by the ToddlerBot project |

No published policy was found for the Barkours and the OP3. MuJoCo Playground
publishes only their training configuration. The lab's own trainer (R12) starts
from that configuration and trains on the Menagerie model.

None of these policies observes the base velocity. They read simulated
orientation, angular velocity and joint state without sensor error.

**ToddlerBot licence:** the project's code is MIT. The checkpoint is in the
public Google Drive folder that its README links, without a licence file. The
lab downloads it by checksum and does not redistribute it. This replaces the
note of [2026-11-15](../r36-vendor-controllers-2026-11-15/README.md), which
left the robot out because its checkpoints are not in its repository.

## Walking screen

The screen of [2026-11-15](../r36-vendor-controllers-2026-11-15/README.md):
commands go through the operator input path (`/key_vel`), and motion is the
true root pose. Three rounds per robot, 12 runs. No run fell or raised a fault.
The rounds of each robot are nearly identical, so they are not independent
samples.

Distance is along the robot's heading at the start of the phase.

| Robot | Before any command (3 s) | Forward 0.12 m/s (0.72 m) | Reverse (−0.72 m) | Turn 0.25 rad/s (1.5 rad) |
|---|---:|---:|---:|---:|
| Barkour v0 | −0.05 m | **0.03 m** | −0.40 m | 1.03 rad |
| Barkour vB | 0.13 m | 0.48 m | **−0.06 m** | 1.13 rad |
| OP3 | 0.01 m | 0.45 m | −0.72 m | 1.16 rad |
| ToddlerBot 2XC | 0.02 m | 0.50 m | −0.38 m | 0.83 rad |

Unwanted turning: ToddlerBot turned −0.62 rad while walking forward and
0.33 rad in reverse. OP3 turned −0.40 rad in reverse, and Barkour vB 0.20 rad.
ToddlerBot's command limit is 0.1 m/s, so 0.12 m/s asks for 0.60 m there.
`python3 table.py` prints every phase of every round.

## Speed tracking

`track_native.py` runs the same controllers without ROS: 2 s at zero command,
then 10 s of one command. Values are means over the last 5 s. 44 runs, no
falls. Data: `results/tracking-*.txt`.

| Command | Barkour v0 | Barkour vB | OP3 |
|---|---:|---:|---:|
| forward 0.12 m/s | **0.01** | 0.10 | 0.08 |
| forward 0.25 m/s | 0.24 | 0.26 | 0.24 |
| forward 0.5 m/s | 0.49 | 0.49 | 0.58 |
| forward 1.0 m/s | 0.98 | 1.02 | limited to 0.5 |
| reverse 0.25 m/s | −0.25 | −0.27 | −0.20 |
| left 0.2 m/s | 0.19 | 0.21 | **0.04** |
| right 0.2 m/s | −0.21 | −0.20 | **−0.03** |
| turn left 0.4 rad/s | 0.41 | 0.39 | 0.32 |
| turn right 0.4 rad/s | −0.36 | −0.36 | −0.43 |
| 0.5 m/s with 0.5 rad/s | 0.47, 0.51 | 0.51, 0.49 | 0.59, 0.44 |

| Command | ToddlerBot 2XC |
|---|---:|
| forward 0.05 / 0.1 m/s | 0.07 / 0.09, turning at −0.09 / −0.13 rad/s |
| reverse 0.1 m/s | −0.07 |
| left / right 0.05 m/s | 0.02 / −0.02 |
| turn ±0.4 rad/s | 0.30 / −0.45 |
| turn ±1.0 rad/s, limited to 0.6 | 0.47 / −0.62 |
| 0.1 m/s with 0.4 rad/s | 0.08, 0.16 |

- **The Barkours** follow every command of 0.25 m/s and more. v0 stands still
  at 0.12 m/s. vB hardly reverses at 0.12 m/s.
- **OP3** walks and turns, but hardly sidesteps.
- **ToddlerBot** is slow by design and curves while walking. It was trained to
  walk or to turn, not both at once. In an earlier probe it fell after 3 to 4 s
  at −1.0 rad/s, so the profile limits the turn rate to 0.6 rad/s.

## Training

All runs: 512 environments, flat ground, randomised, on the CPU.

| Robot | Run | Iterations | Result |
|---|---|---:|---|
| Barkour vB | r1 | 65 | Stopped. Ten times the action-rate penalty of the final runs |
| | r2 | 360 | Stopped. Initial noise 1.0: the noise grew and it did not learn to track |
| | r3 | 1500 | Initial noise 0.4. Walks at 0.5 m/s, ignores slow, sideways and turn commands |
| | r4 | +700 | Smaller tracking tolerance. Still ignores 0.12 m/s |
| | **r5** | +800 | Half of the commands slowed down. Follows every tracking command |
| Barkour v0 | r1 | 1500 | Ignores 0.12 and 0.25 m/s and sideways commands |
| | r2 | +700 | As vB r4. Weak in reverse and in left turns |
| | **r3** | +800 | As vB r5. Only 0.12 m/s still missing |
| OP3 | r1 to r3 | 217 to 334 | Stopped. It only learned to stand, also with single stance paid |
| | **r4** | 1500 | Gait clock of 1.5 Hz, only the legs move. Walks |

Two changes to the trainer made the difference. Both are described in the
[training tutorial](../../../tutorials/legged-policy-training.md):

- **Slow commands.** With the default tolerance, standing still under a slow
  command is paid almost as well as walking. A second stage with a small
  tolerance and more slow commands closes that gap.
- **Gait clock.** The OP3 is paid for lifting each foot on a beat, and
  observes that beat.

OP3 r4 was trained without action delay; the Barkours with up to 20 ms.

The first tracking of Barkour v0 reported a fall through the floor. That was
the probe: its floor had inherited the model's non-colliding default.

## Not done

- **ToddlerBot 2XM:** the project publishes no walking checkpoint for it.
- **Cassie, Halodi EVE R3 and the 15 NASA R2 variants** still have no policy.
- Walls, terrain, pushes, SLAM and Nav2: not tested.
- Other simulators: the controllers need these MuJoCo models.
- Raw logs: `/workspace/molar/robot_lab_runtime/r36-last-walkers-20261224/`.
  Training runs: `/workspace/molar/robot_lab_runtime/training/`.
