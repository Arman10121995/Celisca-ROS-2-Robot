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

## Is it the wheel command? (`run_parked3.sh`, `run_parked4.sh`, `run_damping.sh`)

**Diagnostic.** A temporary runtime log, while the base command was zero
and a wheel turned, recorded every 2 s the wheels' applied velocity
targets, rates and efforts, and once the live drive gains.

| Run | Change | Base drift in 120 s | Wheel turn (right / left) |
|---|---|---|---|
| `parked3-isaac.json` | wheel log | 12.7 mm | 0.106 / 0.149 rad |
| `parked4-isaac.json` | wheel log and live gains | 2.1 mm | 0.019 / 0.022 rad |
| `damped-parked-1.json` | wheel damping capped at 120 Nm s/rad | 63.4 mm | −1.090 / −0.288 rad |
| `damped-parked-2.json` | the same | 63.9 mm | −1.100 / −0.291 rad |

**What the log showed.**

- **The applied wheel target is exactly 0**, in every line of both logged
  runs. Nothing on the ROS side commands the wheels.
- **The live drives are as authored:** kp 0, kd 5.7e5 Nm s/rad (the
  runtime's 1e4 per degree), effort cap 6 Nm.
- **The parked wheels still jitter.** Rates reached up to 0.81 rad/s, while
  the reported effort had a median of 0.15 Nm and a maximum of 2.6 Nm. A
  damper that strong would sit at its 6 Nm cap at those rates.
- **The drift varies widely** from run to run: 2–64 mm.

**One change tried.** A capped wheel drive saturates at about 1e-5 rad/s,
so a chattering drive was a candidate. The source-loss wheels (TIAGo only)
got damping of cap / 0.05 rad/s = 120 Nm s/rad.

- The parked drift was unchanged, 63–64 mm.
- The fetch then failed 0/2. Run 1 passed the close and timed out lifting,
  on the same 0.024 rad wrist error. Run 2 timed out at the close.

The change and the log were removed again; they are kept as
`wheel-diagnostics-and-damping.patch`.

**Reading.**

- The wheel command is not the cause: the target is zero and the drive is
  configured as intended.
- The wheel joint turns while its drive reports far less torque than its
  law demands. This matches the Isaac flipper joints, which a hard joint
  velocity bound had made back-drivable
  ([R10.7](../r107-isaac-flipper-step-2026-12-07/README.md)).

**Source wheel losses ruled out** (`run_nolosses.sh`). A temporary runtime
build skipped authoring the source wheel losses (2 Nm static and dynamic
axis friction, viscous friction). The installed asset contract was not
changed, and the install was rebuilt afterwards.

| Run | Base drift in 120 s | Wheel turn (right / left) |
|---|---|---|
| `nolosses-parked-1.json` | 64.1 mm | 0.389 / 1.017 rad |
| `nolosses-parked-2.json` | 53.1 mm | 0.335 / 0.824 rad |

The drift is the same without them.

**Cause found: the casters' source friction** (`run_nocaster.sh`). A
temporary runtime build skipped the source collider friction. The fixed
caster spheres then had the floor's default friction instead of the
source's 0.01 under the min combine.

| Run | Base drift in 120 s | Wheel turn (right / left) |
|---|---|---|
| `nocaster-parked-1.json` | 0.0 mm | 0.0075 / 0.0055 rad |
| `nocaster-parked-2.json` | 0.0 mm | not recorded (no joint states at the start) |

**Reading.**

- With nearly frictionless caster spheres, the PhysX contacts let the
  parked base creep forward and turn its wheels.
- With ordinary friction it holds still, as MuJoCo does with the source
  values.

**Decision left open.** The 0.01 caster friction is the source's authored
value, applied through the hash-checked asset contract
(`isaac_source_friction`). Changing it on Isaac changes a source gate, so it
was not done here. The options are:

- an Isaac-only caster friction in the contract, recorded as a lab change;
- swivel casters instead of the source's fixed spheres;
- a PhysX-side fix for low-friction contacts (no fix is known).

Until then the Isaac TIAGo fetch is expected to keep failing at the close.

## Next

- **Choose the caster option** (needs the asset owner's agreement).
- **Then the fetch.** Repeat it with the chosen caster model.

## Files

- **Scripts.** `run_round.sh`, with `progress.txt`; `parked_base_probe.py`
  and `run_parked.sh` to `run_parked4.sh`, with `progress-parked.txt`;
  `run_nolosses.sh`, with `progress-nolosses.txt`; `run_nocaster.sh`, with
  `progress-nocaster.txt`;
  `run_damping.sh`, with `progress-damping.txt`.
- **Removed change.** `wheel-diagnostics-and-damping.patch`.
- **Results.** `run-1.json`, `run-2.json`: the stages, the 2 Hz trace and
  the interlock probe. `parked-isaac.json`, `parked-mujoco.json` and
  `parked2-isaac.json` to `parked4-isaac.json`, `parked3-wheel-log.txt`,
  `parked4-wheel-log.txt`, `damped-parked-*.json` and `damped-fetch-*.json`
  hold the parked-base work.
- **Launch logs.** Kept in `robot_lab_runtime/v6-isaac-tiago-fetch-20261208`,
  hashed in `runtime-sha256.txt`.
