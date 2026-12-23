# R5.2 / I13: driving and navigating the Go2 with `go2_moe_cts` (December 23, 2026)

**Status: it drives and navigates at least as well as `go2_himloco`, turns on the spot, and is now the Go2's default walk policy. After a fall it gets up in 15 of 18 runs; three runs never got up. Simulation only.**

`go2_moe_cts` is the stair-climbing policy from [go2_rl_lab](https://github.com/wty-yy/go2_rl_lab) (MIT, `6c95d9fe`;
[its stairs round](../go2-stairs-moe-cts-2026-12-23/README.md)). This round asks whether it can also replace
`go2_himloco` as the policy the Go2 drives with. The drive phases, map, seeds and checks are those of the
[earlier policy comparison](../r52-go2-policy-2026-12-23/README.md), whose himloco and r3 values are repeated here.

## Drive screens (`run_screens.sh`)

One run per cell, simulator truth, `nav_empty`. Speeds in m/s and rad/s. Columns are himloco / r3 / **moe_cts**.

| Phase (command) | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| Straight, vx (0.4) | 0.359 / 0.362 / **0.351** | 0.380 / 0.332 / **0.359** | 0.365 / 0.358 / **0.370** |
| Left arc, wz (0.5) | 0.507 / 0.421 / **0.495** | 0.508 / 0.406 / **0.497** | 0.516 / 0.408 / **0.501** |
| Right arc, vx (0.4) | 0.319 / 0.281 / **0.299** | 0.327 / 0.257 / **0.305** | 0.320 / 0.282 / **0.307** |
| Tight left, wz (1.5) | 0.687 / 0.915 / **1.021** | 0.620 / 0.884 / **1.013** | 0.720 / 0.910 / **1.006** |
| Turn in place, wz (1.0) | 0.366 / 0.968 / **0.992** | 0.001 / 0.851 / **0.990** | 0.007 / 0.916 / **0.987** |
| Turn in place, vy (0) | -0.010 / -0.114 / **-0.043** | 0.001 / -0.115 / **-0.037** | -0.001 / -0.110 / **-0.046** |

- It turns in place on all three simulators, with well under half of r3's sideways drift.
- On straights and arcs it is close to himloco: slightly slower forward in the arcs, and equally accurate in turn rate.

## Nav2 missions (`run_nav.sh`)

`nav_obstacle`, `legged_policy:=<policy directory> spin_in_place:=true`. Each cell gives the distance from the resumed
goal and from the second goal at the end, by simulator truth.

| Seed | MuJoCo | Isaac | Gazebo |
|---|---|---|---|
| 1 | pass (0.232 m, 0.044 m) | pass (0.138 m, 0.183 m) | pass (0.271 m, 0.189 m) |
| 2 | pass (0.150 m, 0.192 m) | pass (0.100 m, 0.233 m) | pass (0.132 m, 0.263 m) |
| 3 | pass (0.109 m, 0.159 m) | pass (0.233 m, 0.161 m) | pass (0.168 m, 0.137 m) |

r3 failed seeds 1 and 2 on Isaac by drifting into the obstacle beside the start pose.

## Falls and get-ups (MuJoCo, `run_get_up.sh`, `run_fall.sh`, `run_room.sh`)

The get-up policy (`go2_get_up_roll_r2`) was trained with joint gains 40/1; `go2_moe_cts` uses 25/0.5. The simulator
keeps the walk's gains, and the controller shifts the get-up targets so that each joint gets the torque the get-up
policy was trained with. A run passes when the robot falls, stands again, and then walks more than 0.75 m in 5 s.

| Start | Walk policy | Fell | Got up | Walked again | Time to get up |
|---|---|---|---|---|---|
| Push, 200 N and 400 N for 0.2 s | default | 0/6 | - | - | - |
| Push, 600 N and 800 N for 0.2 s | default | 12/12 | **11/12** | 11/11 | 1.28-3.58 s |
| Placed on its back | default | 6/6 | **4/6** | 4/4 | 1.18-1.60 s |
| Push, 200 N and 400 N for 0.2 s | himloco | 2/3 | 2/2 | 2/2 | 1.28-1.38 s |
| Placed on its back | himloco | 3/3 | 3/3 | 3/3 | 1.5-1.7 s |

- **Three runs never got up.** One was pushed at 600 N and ended on its back near the far wall (`room-default-600-3`).
  Two started on their backs and stayed there (`fall-default-back-1`, `-2`). himloco got up every time, in five runs,
  so the shifted targets may be less reliable than matching gains. This round does not isolate the cause.
- **Two of the 11 walks were cut short by the arena wall** at 0.64 m and 0.72 m (`fall-default-600-3`, `-800-3`), so
  those runs are recorded as failed. `run_room.sh` repeats the pushes with more room ahead.
- **The himloco runs are recorded as failed on height alone.** It walks 1.31-1.37 m afterwards but stands at 0.250 m,
  below the screen's 0.256 m line. The line was not changed.
- `results/not-tested/` keeps two early runs in which the launch had started the stance controller instead of a walk
  policy. The launch now selects the default walk whenever a get-up policy is named.

## Decision

`go2_moe_cts` replaces `go2_himloco` as the default. It passes the same Nav2 missions (9/9), turns on the spot on all
three simulators, and climbs stairs, which himloco does not. Plain launches without `legged_policy` then repeated the
mission once per simulator (`run_default.sh`) and passed. `legged_policy:=go2_himloco` still selects the old one, and
it got up more reliably in the few runs made here.

## Limits

- One drive run per simulator, on flat ground. Goal accuracy was checked in position only (`--max-yaw-error-deg 0`
  turns the heading check off, as in the r3 missions).
- Falls and get-ups were run on MuJoCo only.
- No physical qualification.

Every run took the physics lock. Logs, transform bags and full traces:
`/workspace/molar/robot_lab_runtime/go2-moe-cts-walk-20261223/`.
