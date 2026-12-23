# R5.2 / I13: the Go2 climbs stairs with go2_rl_lab's MoE-CTS policy (MuJoCo, 2026-12-23)

**Result: 12 of 12 passed when told to stop on the top deck**: nine of nine on 18 cm steps and three of three on 10 cm
steps, at 0.4, 0.6 and 0.8 m/s. The lab's default Go2 policy, `go2_himloco`, did not climb the 18 cm steps at any of
these speeds ([its round](../go2-stairs-himloco-2026-12-23/README.md)).

Implemented, experimental; this round is MuJoCo only and going up only. Isaac, Gazebo and descents followed the same day
([backends round](../go2-stairs-backends-2026-12-23/README.md)). No physical qualification.

## Source and licence

| Part | Source | Licence |
|---|---|---|
| Policy `go2_moe_cts` | [go2_rl_lab](https://github.com/wty-yy/go2_rl_lab) at `6c95d9fe` | MIT (Tianyang Wu) |

The policy uses only the robot's own sensors: angular rate, gravity direction, joint positions and velocities, and its
last actions, over ten steps. It has no camera, lidar or height map.
`scripts/provision_go2_rl_lab_policy.py` exports it to ONNX and writes its settings. Peak joint torque is clamped to
its declared 23.4 N·m.

## The test

`scripts/screen_stairs.py` drives the Go2 (`unitree_go2`) forward along a line for 40 s and reads its true pose. A run
passes when the robot climbs all five steps and never falls. Nothing about the stairs reaches the policy.

- **Stairs.** `terrain_stairs` has five 0.18 m steps, then a 4.4 m deck with a sheer 0.9 m end. `terrain_stairs_low`
  has five 0.10 m steps and a deck with a 0.5 m end.
- **Stopping.** The first runs kept driving forward, off the deck's far end. `--stop-x 0.4`, new in the screen, commands
  zero once the robot is well onto the deck; it then has to stand there until 40 s. The pass limits did not change.

## Results

Stopping on the deck:

| Runs | Steps | Speed | Climbed | Rise | Reached x = 0.4 | Lowest upright (1 = level) | Result |
|---|---|---|---|---|---|---|---|
| deck-0.4-1, 2, 3 | 18 cm | 0.4 m/s | 5/5 | 0.918 m | 23.1-23.5 s | 0.88-0.89 | 3/3 pass |
| deck-0.6-1, 2, 3 | 18 cm | 0.6 m/s | 5/5 | 0.919-0.923 m | 15.6 s | 0.87-0.88 | 3/3 pass |
| deck-0.8-1, 2, 3 | 18 cm | 0.8 m/s | 5/5 | 0.921-0.923 m | 11.3-11.5 s | 0.88-0.89 | 3/3 pass |
| lowdeck-0.4, 0.6, 0.8 | 10 cm | each | 5/5 | 0.518-0.524 m | 22.5, 15.2, 11.2 s | 0.94-0.96 | 3/3 pass |

Driving on without a stop (kept as run):

| Run | Steps | Result |
|---|---|---|
| flight-0.4, 0.6, 0.8 | 18 cm | **fail**: climbed 5/5, then walked off the 0.9 m end and fell |
| low-0.4, low-0.6 | 10 cm | pass: climbed 5/5 and came down the 0.5 m end upright |
| low-0.8 | 10 cm | **fail**: climbed 5/5, went off the end, reached the arena wall and flipped at 33.6 s |

The three `high-*` rows in `progress.txt` have no result: the launch refused them, because localization mode needs a 2D
map and `terrain_stairs_flight` has none. The 18 cm runs therefore use `terrain_stairs`.

**Contact and effort.** Each foot touched the ground for 73-88 % of the time in the `deck` runs, standing included.
The calf joints reached the 23.4 N·m clamp in every `deck` run, so there is no torque margin on the steepest strides.
Each result file has the trace of pose, joint effort and foot contact.

## Limits

- One simulator, one flight per height, one heading, straight up. Going down a flight was not measured here.
- The runs repeat one start pose; they show repeatability, not robustness to a different approach.
- The robot has the lab's contact friction and no payload.

## Files

- `run_screen.sh`, `run_flight.sh`, `run_deck.sh`, `run_case.sh`, `progress.txt`.
- `results/`: the traces are thinned to 10 Hz. The peak values were computed on the full trace.
- Logs and full traces: `/workspace/molar/robot_lab_runtime/go2-stairs-moe-cts-20261223/` (`full/`).

Every run took the physics lock.
