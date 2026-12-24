# G1 gets up after a fall on MuJoCo and Isaac (2026-12-24)

The Unitree G1 (29 joints) got up in all 22 falls of this round and walked again each time.
In two of the 24 runs the push did not topple it, so there was no fall to recover from.
This is simulator evidence for one flat floor; nothing here was run on a real G1.

- **Walking:** `g1_robomimic_locomotion`.
- **Get-up:** `g1_get_up`, the `getup_v8` export of [g1-getup-rl](https://github.com/ovc24/g1-getup-rl)
  (MIT, revision `8f820f0c`), unchanged. It drives 23 of the 29 joints; the others hold the walking pose.
- **Switch:** `legged_recovery_policy:=g1_get_up`. Past 1.0 rad of tilt the get-up policy takes over;
  after 1 s upright and settled the walking policy resumes.

## Results

Three runs per cell, `run_all.sh`. "Up after" is the time from the fall to standing at 0.76 m.
Every robot that got up then walked 1.08–1.38 m on a 0.3 m/s command and was upright at the end.

| Fall | MuJoCo: up after (s) | Retries | Isaac: up after (s) | Retries |
|---|---|---|---|---|
| Starts on its back | 3.72, 3.72, 3.72 | 0, 0, 0 | 3.52, 3.52, 3.50 | 0, 0, 0 |
| Starts on its front | 15.18, 20.98, 15.18 | 2, 3, 2 | 9.23, 9.29, 9.29 | 1, 1, 1 |
| Starts on its side | 9.48, 9.48, 9.48 | 1, 1, 1 | 5.25, 4.04, 3.94 | 0, 0, 0 |
| 800 N push for 0.2 s | 4.14, no fall, no fall | 0, –, – | 9.78, 9.58, 21.83 | 1, 1, 3 |

MuJoCo push runs 2 and 3 count as failed screens in `results/` (exit 1, "fell": false): the robot
kept its feet, lowest base height 0.64 m.

The MuJoCo repeats are nearly identical because the simulator is close to deterministic. They show
that the result repeats, not that it holds over varied falls.

## What it took

1. **Go limp first.** Upstream lets the robot come to rest before it starts. The controller does the
   same (`settle` in `source.json`), then starts the policy.
2. **A retry that changes the pose.** From its front the policy alone never got up in the
   hand-stepped MuJoCo probe (0 of 6; side 3 of 6). After 5 s without success the controller now
   swings the legs for 0.8 s (`retry_pose`), which rolls the robot over, and starts again. With it the probe
   gave 31 of 32. The lab found this pose by random search in MuJoCo; it is not from upstream.
3. **Isaac had no collision shapes for most of the G1.** Its URDF names meshes relative to its own
   directory (`meshes/pelvis.STL`), and the lab's temporary copy for Isaac lost that directory. A fallen G1
   sank through the floor (`try-front`: lowest base height −0.20 m, 8 retries, never up). The spawner
   now writes absolute mesh paths. The repeat (`try2-front`) passed.

## Earlier results this affects

Every earlier G1 result on Isaac was measured without those collision shapes. Walking uses the feet, so
the walking screens were repeated with the fix: see [Walking recheck](#walking-recheck). The same
fault applied to the other models whose URDF has relative mesh names (H1-2, the Dex3 hand, ProboL and the
Molar HRI arm); their Isaac runs were not repeated here.

## Trial runs

| Run | Result |
|---|---|
| `try-back` | up after 3.72 s |
| `try-push` (500 N) | never fell; the round uses 800 N |
| `try-front` (Isaac) | failed, missing collision shapes (above) |
| `try2-front`, `try2-push` (Isaac, fixed) | up after 9.72 s and 5.11 s |

## Walking recheck

Same screens as on [December 7](../v4-legged-motion-2026-12-07/README.md): 8 s each, measured motion as
a share of the command. All three repeats pass (limits 0.7–1.3), and nothing changed for walking.

| Run | Forward 0.3 m/s | Turn 0.5 rad/s | Arc: distance / turn |
|---|---|---|---|
| December 7, shapes missing | 0.79 | 0.88 | 0.86 / 0.81 |
| `isaac-1` | 0.78 | 0.89 | 0.87 / 0.81 |
| `isaac-2` | 0.79 | 0.88 | 0.86 / 0.79 |
| `isaac-3` | 0.79 | 0.89 | 0.88 / 0.80 |

The G1's Isaac terrain and Nav2 missions were not repeated.

## Not covered

- Gazebo.
- Stairs, slopes, obstacles, or a fall against a wall.
- Falls while turning or carrying a load.
- A real robot. The retry swing is fast and was never checked against hardware limits.

## Files

- `run_all.sh`, `run_case.sh`: the round. `table.py <results directory>` prints the results.
- `results/`: one report per run. `progress.txt`: exit codes and times.
- `run_walk_recheck.sh`, `walk/`: the walking screens.
