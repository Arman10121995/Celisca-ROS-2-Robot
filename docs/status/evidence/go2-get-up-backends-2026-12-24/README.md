# Go2 gets up after a fall on Isaac, Gazebo and MuJoCo (2026-12-24)

With the final controller the Go2 got up in 18 of 18 falls, six on each simulator, and walked again
each time. On December 23 the same pair of policies got up in 15 of 18 MuJoCo falls; three
robots stayed on the ground, and get-ups had not been run on Isaac or Gazebo.

- **Walking:** `go2_moe_cts`, the default.
- **Get-up:** `go2_get_up`, the lab-trained `get_up_roll` policy of
  [November 17](../go2-get-up-roll-r2-2026-11-17/README.md), now shipped with the adapter package.
- **Switch:** `legged_recovery_policy:=go2_get_up`.

## Results

Round 2 (`results-2/`), the final controller. Each cell lists the time from the fall to standing at 0.32 m,
in seconds. The robots then walked 0.97–1.35 m on a 0.3 m/s command.

| Fall | Isaac | Gazebo | MuJoCo |
|---|---|---|---|
| Starts on its back | 1.23, 2.28, 2.59 | 1.26, 3.04, 1.90 | 2.16, 1.80, 6.84 (1 retry) |
| 800 N push for 0.2 s | 1.90, 2.21, 5.67 | 1.86, 3.00, 2.88 | 1.50, 3.12, 2.42 |

Round 1 (`results/`) ran before the last controller change, 17 of 18:

| Fall | Isaac | Gazebo | MuJoCo |
|---|---|---|---|
| Starts on its back | 2.68, 2.59, 2.15 | 2.52, 3.56, 3.56 | 1.28, 1.50, 7.56 (1 retry) |
| 800 N push for 0.2 s | 3.37, 10.60 (1 retry), 2.31 | 3.00, **failed to start**, 2.08 | 2.20, 1.86, 1.96 |

The failure, `gazebo-push800-2`, was not a get-up: Gazebo stayed paused and the robot never ran. After the
fix below, three more pushes (`gazebo-push800-4` to `-6`) passed in 2.30, 2.20 and 2.54 s.

## What changed

- **Retry.** After 5 s without success the controller folds the legs for 0.8 s and lets the get-up policy
  start again. The three December 23 failures had no second attempt. Between the rounds one
  fault was fixed: the 5 s clock kept running while the robot was already upright, which could
  trigger a burst of retries.
- **Gazebo push.** The lab's push did nothing on Gazebo. A small world plugin
  (`src/robot_lab_maps/systems/force_pulse.cc`) now applies it.
- **Gazebo IMU.** Its orientation was relative to the spawn pose, so a robot spawned on its back read as
  upright. The Go2 model now reports it in the world frame.
- **Gazebo start.** The unpause request is repeated until the clock runs.
- **Isaac.** Spawn roll, spawn pitch and the push are now supported.

## Limits

- One flat, empty floor, two kinds of fall, three runs per cell.
- The push throws the robot several metres, so the runs start at y −4.5 m to keep it off the wall. Falls
  against an obstacle were not tested.
- Nothing was run on a real Go2.

## Files

- `run_all.sh`, `run_case.sh`: the round; `ROUND=results-2` selects the output directory.
- `python3 ../g1-get-up-2026-12-24/table.py <results directory>` prints the results.
- `progress.txt`: exit codes and times.
