# MuJoCo Playground policies in the lab (R3.6, 2026-12-23)

Claude. Implemented, experimental. MuJoCo only, Display mode, flat ground.

Five more legged robots walk with a published policy, on the model it was
trained on. The policies are the ONNX joystick actors of the sim-to-sim demos in
[MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground)
(`2ad34e5`, Apache-2.0). Each robot's meshes come from the pinned MuJoCo
Menagerie under that robot's own license.

| Profile | Robot |
|---|---|
| `policy_playground_apollo` | Apptronik Apollo |
| `policy_playground_berkeley_humanoid` | Berkeley Humanoid |
| `policy_playground_go1` | Unitree Go1 |
| `policy_playground_g1` | Unitree G1 |
| `policy_playground_booster_t1` | Booster T1 |

Apollo and Berkeley Humanoid had no controllable profile before. The
Menagerie originals stay display-only: they are different models, and their
display reason now names the profile that walks.

**The policies read the simulator's true base velocity.** A real robot has to
estimate it, so these results say nothing about hardware.

## Walking screen

This is the screen of
[2026-11-15](../r36-vendor-controllers-2026-11-15/README.md): commands go
through the operator input path (`/key_vel`), and motion is the true root
pose. Three rounds per robot, 15 runs. No run fell or raised a fault, and the
three rounds of each robot agree within 0.05 m and 0.05 rad.

First round. Distance is along the robot's heading at the start of the phase.

| Robot | Before any command (3 s) | Forward 0.12 m/s (0.72 m) | Reverse (−0.72 m) | Turn 0.25 rad/s (1.5 rad) | Commands stop (3 s) |
|---|---:|---:|---:|---:|---:|
| Apollo | 0.79 m | 0.54 m | −0.74 m | 1.66 rad | −0.03 m |
| Berkeley Humanoid | −0.04 m | 0.59 m | −0.62 m | 1.48 rad | 0.03 m |
| Booster T1 | −0.02 m | 0.72 m | −0.44 m | 1.59 rad | 0.03 m |
| Unitree G1 | 0.40 m | 1.38 m | **0.28 m** | 1.85 rad | 0.41 m |
| Unitree Go1 | 0.00 m | **0.01 m** | **−0.01 m** | **0.04 rad** | 0.00 m |

- **Go1 ignores commands this small.** It needs about 0.25 m/s or more, see below.
- **G1 never stands still.** It drifts forward at 0.13 m/s with no command, so
  a slow reverse command still moves it forward.
- **Apollo steps 0.79 m forward when it starts,** between 1 and 2 s after
  spawning, and then stands. Leave a metre free in front of it.
- Walking robots also turn by up to 0.5 rad during a straight 6 s phase.

`python3 table.py` prints every round.

## Speed tracking

`track.py` runs the same controller without ROS: 2 s at zero command, then
10 s of one command. Values are means over the last 5 s. 50 runs, no falls
([data](results/track-10s.json)).

| Command | Apollo | Berkeley Humanoid | Booster T1 | G1 | Go1 |
|---|---:|---:|---:|---:|---:|
| none | −0.06 | 0.01 | 0.00 | **0.13** | 0.00 |
| forward 0.25 m/s | 0.22 | 0.21 | 0.24 | **0.45** | **0.12** |
| forward 0.5 m/s | 0.47 | 0.45 | 0.48 | 0.60 | 0.51 |
| forward 1.0 m/s | 0.89 | 0.85 | 0.87 | 0.95 | 1.02 |
| reverse 0.4 m/s | −0.41 | −0.30 | −0.29 | −0.18 | −0.38 |
| left 0.3 m/s | 0.27 | 0.17 | 0.20 | **0.06** | 0.15 |
| right 0.3 m/s | −0.25 | −0.14 | −0.23 | −0.18 | −0.17 |
| turn left 0.5 rad/s | 0.52 | 0.51 | 0.50 | 0.46 | **0.12** |
| turn right 0.5 rad/s | −0.47 | −0.42 | −0.45 | −0.39 | −0.21 |

Go1 turns poorly on the spot but well while walking: 0.40 rad/s of 0.4 at
0.35 m/s.

## Are the G1 drift and the weak Go1 turns ours?

Probably not.

- The observation order, sensors, gait clock, gains, action scale and cadence
  were compared line by line with the upstream demo scripts and match.
- `compare_vendor_scene.py` runs the same controller in the untouched upstream
  scene. G1 and Berkeley Humanoid give identical numbers and Go1 is within
  0.02 ([data](results/vendor-scene-10s.json)), so the lab's model changes are
  not the cause.

The upstream scripts themselves were not run, so an error shared by both
runs, in the controller, is not excluded.

## Lab changes

Recorded in each profile's `locomotion.yaml`:

- The scene's floor and lights are left out, because the selected world owns them.
- The training floor's friction (0.6) is set on the feet.
- An operator command watchdog (0.5 s) and a latched fall stop are added.
- The robot's joint targets come from the policy from the start, also at zero
  command. After a stop the servos cannot be switched off, so they follow the
  measured joints and only damp.

Every file carries a sha256, and the controller refuses a changed one.

## Not done

- Walls, terrain, pushes, SLAM and Nav2: not tested.
- Other simulators: the policies need this MuJoCo model and its sensors.
- Raw logs: `/workspace/molar/robot_lab_runtime/r36-playground-20261223/`.
