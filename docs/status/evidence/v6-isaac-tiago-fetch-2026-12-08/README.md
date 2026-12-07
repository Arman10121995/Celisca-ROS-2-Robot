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

**Why the base can creep.**

- The Isaac wheels are velocity drives with a zero target (damping 1e4),
  limited by the source wheel effort, plus the source 2 Nm static friction.
- 0.7 mm/s is 0.007 rad/s at the 0.0985 m wheel. That already asks the
  drive for 70 Nm, so the drives are at their effort limit, and the base is
  being pushed forward harder than they can resist.
- What pushes it has not been measured.

## Next

- **Parked-base creep probe.** TIAGo on Isaac with the arm still, then the
  arm extended, then gripping; log the wheel efforts and the base drift.
  This separates arm reaction from caster or contact drift.
- **Then the hold itself.** Hold the base at its arrival pose while the arm
  works, either with a position-hold on the wheels or with a brake while the
  interlock inhibits driving.

## Files

- **Script.** `run_round.sh`, with `progress.txt`.
- **Results.** `run-1.json`, `run-2.json`: the stages, the 2 Hz trace and
  the interlock probe.
- **Launch logs.** Kept in `robot_lab_runtime/v6-isaac-tiago-fetch-20261208`,
  hashed in `runtime-sha256.txt`.
