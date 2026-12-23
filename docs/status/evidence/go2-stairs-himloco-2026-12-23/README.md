# R5.2 / I13: the default Go2 policy does not climb stairs (MuJoCo, 2026-12-23)

**Result: 0 of 12 passed when told to stop on the top deck**: none of nine on 18 cm steps and none of three on 10 cm
steps, at 0.4, 0.6 and 0.8 m/s. One earlier 10 cm run without a stop passed. The policy is
`go2_himloco`. For stairs use `go2_moe_cts`, which passed the same twelve ([its round](../go2-stairs-moe-cts-2026-12-23/README.md)).

Same robot (`unitree_go2`), maps, start, screen and pass limits as that round, which describes the test. The policy
sees no stairs either: it has no camera, lidar or height map. Its declared joint torque limit is higher (33.5 N·m on
the calf, against 23.4), so torque is not why it fails here.

## Results

Stopping on the deck (`--stop-x 0.4`):

| Run | Steps | Speed | Climbed | What happened |
|---|---|---|---|---|
| deck-0.4-1, 2, 3 | 18 cm | 0.4 m/s | 1 of 5, each | stalled on the first steps for the rest of the 40 s, upright |
| deck-0.6-1, 2 | 18 cm | 0.6 m/s | 2 of 5, each | tipped over backwards at 16.7 s and 24.3 s |
| deck-0.6-3 | 18 cm | 0.6 m/s | 1 of 5 | hit the first step and flipped backwards at 1.4 s |
| deck-0.8-1 | 18 cm | 0.8 m/s | 1 of 5 | slid off the side of the stairs and walked past them on the floor |
| deck-0.8-2 | 18 cm | 0.8 m/s | 3 of 5 | tipped over backwards at 22.3 s |
| deck-0.8-3 | 18 cm | 0.8 m/s | 0 of 5 | reared up at the first step, landed on its feet; Safe Stop held it there |
| lowdeck-0.4 | 10 cm | 0.4 m/s | 3 of 5 | stalled, upright |
| lowdeck-0.6 | 10 cm | 0.6 m/s | 3 of 5 | fell at 7.3 s |
| lowdeck-0.8 | 10 cm | 0.8 m/s | 3 of 5 | slid off the side after 8 s and walked past the stairs on the floor |

In `deck-0.8-3` the robot tilted 1.03 rad. The policy controller stops at 1.0 rad and holds a standing pose until it is
reset, so the result file says "not fallen" although the attempt ended there.

Driving on without a stop (the first runs):

| Run | Steps | Climbed | Result |
|---|---|---|---|
| flight-0.4 | 18 cm | 1 of 5 | **fail**: stalled |
| flight-0.6 | 18 cm | 1 of 5 | **fail**: fell at 7.2 s |
| flight-0.8 | 18 cm | 0 of 5 | **fail**: fell at 28.6 s |
| low-0.4 | 10 cm | 5 of 5 | **fail**: fell at 30.3 s near the far end of the deck |
| low-0.6 | 10 cm | 4 of 5 | **fail**: fell at 12.4 s |
| low-0.8 | 10 cm | 5 of 5 | pass: and came down the 0.5 m end upright |

The three `high-*` rows in `progress.txt` have no result: the launch refused them, because localization mode needs a 2D
map and `terrain_stairs_flight` has none.

`low-0.8` and `lowdeck-0.8` give the robot the same command until it reaches the deck, and one passed and the other did
not. One run per speed is therefore not enough to judge this policy on 10 cm steps.

## Files

- `run_screen.sh`, `run_flight.sh`, `run_deck.sh`, `run_case.sh`, `progress.txt`.
- `results/`: the traces are thinned to 10 Hz. The peak values were computed on the full trace.
- Logs and full traces: `/workspace/molar/robot_lab_runtime/go2-stairs-himloco-20261223/` (`full/`).

Every run took the physics lock.
