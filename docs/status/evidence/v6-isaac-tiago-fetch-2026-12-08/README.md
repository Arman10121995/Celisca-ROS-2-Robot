# V6/I6: TIAGo fetch on Isaac with the symmetric jaw coupling (December 8, 2026)

**Status: not passed, 0/2.** Both runs stopped at the grasp with the same
cause:

- The jaws closed on the block and held it.
- During the close the mobile base crept forward and dragged the gripped
  block along the table.
- The wrist was pushed 0.024 rad off its target, so the close stage never
  settled.

The symmetric jaw coupling (Codex, November 20) closed both jaws evenly on
the block.

## Protocol

`run_round.sh`, as the November 17–18 Isaac attempts:

- **Setup.** `asset_pal_tiago` on Isaac in display mode, on `mobile_fetch_lab`.
- **Task.** `arm_pick_place_check.py`: fetch `fetch_block` (40 × 40 × 150 mm,
  100 g) to `drop_table`.
- **Interlock probe.** A base command sent while the arm moves must not move
  the base.
- **Judging.** Simulator truth, with a 2 Hz base, object and finger trace.

## Results

| Stage | Run 1 | Run 2 |
|---|---|---|
| Drive to the pickup table | 16.9 s, base at x 0.806 | the same |
| above_object, down_to_grasp | passed; tool estimate within 2 mm of the plan | passed |
| close | jaws at 0.0197 / 0.0200 rad (the 40 mm block); **timed out after 30 s** | jaws 0.0195 / 0.0202; timed out |
| Interlock probe | base inhibited, moved 0.1 mm | the same |

**Failure message (both runs).** "stage close timed out (worst joint
arm_7_joint 0.0240 rad from its target; 1 over the 0.01 rad settle
tolerance)".

## Where the error comes from

**What the run-1 trace shows during the close** (39.1 s to 68.1 s):

| | Start | End |
|---|---|---|
| Base x | 0.8114 | 0.8317 (+20 mm) |
| Block x, world | 1.450 | 1.476 |
| Block in the base frame | 0.6386 | 0.6447 |

**Reading.**

- The block stays almost fixed in the base frame. The base creeps forward
  at about 0.7 mm/s with a zero command and pulls the gripped block along
  the table.
- The table's friction on the block loads the wrist, which ends 0.024 rad
  from its target.
- The base also crept before the grasp: 5.7 mm between arrival (x 0.8057)
  and the start of the close, about 0.3 mm/s.
- Run 2: the block moved 21 mm during the close.

**Why the base creeps.** See the parked-base probe below. The wheels
themselves turn with no command, on Isaac only.

## Parked-base probe (`parked_base_probe.py`, `run_parked.sh`, `run_parked2.sh`)

**Setup.** TIAGo standing in `mobile_fetch_lab` in display mode, with the arm
at home and no command at all. The base is followed by truth
(`/odom/ground_truth`) for 120 s; the second run also records the wheel
joint angles.

| Run | Base drift in 120 s | Rate | Wheel turn (right / left) |
|---|---|---|---|
| Isaac, `parked-isaac.json` | 60.0 mm, along +x | 0.5 mm/s, rising from about 0.2 to 0.9 mm/s | — |
| MuJoCo, `parked-mujoco.json` | 0.0 mm | 0 | — |
| Isaac, `parked2-isaac.json` | 58.9 mm, along +x | 0.49 mm/s | 0.354 / 0.956 rad |

**Reading.**

- The creep is not caused by the arm. The parked base drifts as fast with
  the arm at home as it did during the grasp.
- The creep is specific to Isaac. MuJoCo holds the same robot exactly.
- The wheels roll; the base does not slide over them. The two wheels' mean
  turn (0.655 rad) at the 0.0985 m radius is 64.5 mm, close to the 58.9 mm
  drift.
- The wheel drives therefore turn although nothing commands the base.
  - Holding still against their 6 Nm limit plus the 2 Nm source friction
    would take more than 160 N of push, which nothing on a flat floor
    supplies.
  - So the drives are more likely following a small non-zero velocity
    target than being overpowered.
  - With an arm, the runtime applies wheel velocities only when the
    articulation targets name the wheels, so that path is the first place
    to look.

## Next

- **Log the wheel drives.** Log their target velocity and effort while
  parked, and find where a non-zero target comes from.
- **Then hold the base.** Hold it at zero while the arm works, and repeat
  the fetch.

## Files

- **Scripts.** `run_round.sh`, with `progress.txt`; `parked_base_probe.py`,
  `run_parked.sh` and `run_parked2.sh`, with `progress-parked.txt`.
- **Results.** `run-1.json`, `run-2.json`: the stages, the 2 Hz trace and
  the interlock probe. `parked-isaac.json`, `parked-mujoco.json` and
  `parked2-isaac.json` hold the parked-base probe.
- **Launch logs.** Kept in `robot_lab_runtime/v6-isaac-tiago-fetch-20261208`,
  hashed in `runtime-sha256.txt`.
