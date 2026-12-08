# R10.7: why the Isaac tracked vehicle reared at the step, and how it now climbs (December 7–8, 2026)

**Status: implemented, experimental. Every stair case now passes on Isaac
as on MuJoCo:**

- the automatic-flipper step, 6 of 6 since fix 3;
- the five-step flight (all five steps, ledge stop at x 2.58);
- up and over (to x 6.0 in 92.6–92.7 s; MuJoCo 92.8 s).

The final law is fix 1 plus fix 3 below. Fix 2 was removed.

- **Diagnosis.** The Isaac track law integrated jitter into a full forward push with a zero
  command. PhysX's reported angular rate carries contact jitter, and the law
  read it through 0.3–0.5 m lever arms. As a result:
  - after the tilt stop at 0.6 rad, the stopped hull kept rearing, to 1.26
    rad;
  - MuJoCo and Gazebo stop at 0.657–0.658 rad.
- **Fix 1: angular rate from the pose change.** The Isaac law now takes the
  angular rate from the pose change over the step, as it already did for the
  linear velocity.
  - With fixed flippers the rear now stops at 0.663–0.668 rad in four runs.
- **Fix 2: flipper joint rate.** Flipper contacts now also move at the
  flipper's own joint rate about its axle, as MuJoCo's per-body velocities do.
  - The automatic-flipper step was crossed on Isaac for the first time: 1 of
    2 runs, against 0 of 9 earlier the same day.
  - The five-step flight reached the second step.
  - The up-and-over course rolled the vehicle over.
- **Regression checks.** The flat probe and the Nav2 goal are unchanged
  (0.050 m).
- **A traction leak, tried and removed** (`leak-*`, December 8). Decaying
  the traction integral while both belts are commanded still changed
  nothing measurable, so it is not kept:
  - auto step 1 of 3, against 1 of 2;
  - the flight and up-and-over cases swapped which one rolled over.
- **Fix 3: the flipper joints' velocity bound** (`vmax-*`, December 8).
  - The URDF importer had made the servo's 0.3 rad/s rating PhysX's hard
    joint maximum velocity, 17.19 deg/s.
  - Under riser load the flippers were back-driven at up to 2.9 rad/s while
    the drive delivered a median 6 Nm of its 40 Nm.
  - The ROS side already slews the targets at 0.3 rad/s, so the Isaac
    runtime now sets the joints' bound to 20 rad/s.
  - Results:
    - the auto step was crossed 3 of 3, with the hull tilting only 0.31–0.35
      rad;
    - the flight and up-and-over cases stayed upright;
    - the flippers never fell more than 0.5 rad behind their targets;
    - the efforts follow the servo law.
- **Fix 2 removed** (`norate-*`, `final-*`, December 8).
  - With fix 3 in place, the flipper joint-rate term kicked the hull's yaw
    at each riser, and the flight and up-and-over stopped in the policy's
    hold.
  - Without it, both courses complete.
  - It had only compensated for the wrongly bounded flipper joints.

## Protocol

These are the November 21 cases on Isaac with `lab_tracked_strong_flippers`
(40 Nm flipper servos):

- **Step.** `stairs_case.sh`, scored by `stairs_crossing.py`: a single
  0.18 m step on `terrain_stairs`, approached heading +y.
- **Flight.** `course_case.sh` on `terrain_stairs_flight`, five steps in
  100 s.
- **Up and over.** `terrain_stairs_over`, 180 s.
- **Regression checks.** The flat `track_probe.py` and a Nav2 goal on
  `nav_obstacle`.

**Diagnostics.**

- The runtime's track log now prints, every 0.5 s:
  - the net belt force vector and the traction bias of each side;
  - the twist;
  - the origin, PhysX and contact velocities;
  - the angular rate;
  - each flipper's target, angle and measured effort.
- The extracted lines are in each case's `track-log.txt`.

## Diagnosis

**Same rearing up to the stop** (`fixed-diag`, `fixed-diag2`, against the
November 21 MuJoCo run). With fixed flippers, Isaac and MuJoCo matched until
the owner's tilt guard stopped the drive at 0.60 rad:

- the rear began at the same time (t 6.8 s) and place (y −4.93);
- after the stop, MuJoCo held at 0.657 rad;
- Isaac, with a zero command, kept rearing for about 5 s to 1.26 rad.

**The log after the stop.**

- The traction bias (the law's integral of load-weighted slip) kept rising,
  from about 0.5 to its 1.0 limit.
- With it, 150–190 N of net belt force pushed forward and up the riser.
- The hull was still, yet the PhysX angular rate read −0.05 to −0.25 rad/s
  about x.

**Mechanism.**

- The law computes each contact's velocity as the origin's pose-difference
  velocity plus ω × lever.
- PhysX's ω jitter, correlated with the contact impulses, became one-sided
  slip, and the integral rectified it.

**Fix 1** (`isaac_runtime._track_forces`). ω now comes from the hull's
rotation over the step, `log(R_now R_prev^T) / dt`, which is consistent with
the linear term.

## The automatic case: flipper load and joint rate

With fix 1 the stopped hull holds; `fix-auto-*` reared to only 0.70 rad. The
automatic sequence still did not cross.

**What the log shows.**

- The rear flippers were back-driven from their −0.8 rad target to about 0 rad.
- The articulation's gains were correct: kp 80 and kd 4 per radian, cap 40 Nm,
  read back from the controller (`gains2-*`).
- Setting them again through the controller changed nothing
  (`gains-*`, `gains2-*`).
  - The first attempt passed `joint_indices` to `set_gains`, which that API
    does not take.
- The measured joint efforts were only 3–16 Nm, so the load is not a weak drive.

**Fix 2.**

- The law treated a flipper contact as part of the rigid hull. MuJoCo reads
  each body's own velocity.
- `robot_lab_utils.track_drive.joint_frames` (new, unit-tested) gives each
  flipper axle's origin and axis in the root frame from the URDF.
- The Isaac step adds `q̇ · axis × (point − pivot)` for contacts on flipper
  links.

## Results

| Case | Before (Dec 7 morning) | Fix 1 | Fix 1 + gains (`gains*`) | Fix 1 + 2 (`rate-*`) |
|---|---|---|---|---|
| Step, fixed flippers | 1.26 rad, not crossed | 0.665 | 0.663, 0.668 | 0.663 |
| Step, auto (×2) | 1.05 rad ×2, not crossed | 0.70, 0.705, not crossed | 0.70–0.716, not crossed (×4) | **crossed** (0.634) / 1.094 not crossed |
| Five-step flight | stops at the first riser | — | first riser (max z 0.18) | **second step** (max z 0.37), ledge state reached |
| Up and over | stops at the first riser | — | — | **rolled over** (roll 3.14 rad) |
| Flat probe | 1.043 m / 1.413 rad | 0.991 m / 1.391 rad | — | unchanged |
| Nav2 goal | 0.011–0.025 m | 0.050 m | — | 0.050 m |

For reference, MuJoCo and Gazebo cross the auto step every time, MuJoCo and
PyBullet climb all five steps, and both pass up-and-over
([November 21](../r107-tracks-backends-2026-11-21/README.md)).

## A traction leak (`leak-*`, December 8): no effect, removed

**Change tried.** `TrackDrive.stopped_bias_leak_s`: while both belts were
commanded still, the traction bias decayed with a 1 s time constant. Isaac
only, on top of fixes 1 and 2. The patch is kept as `stopped-bias-leak.patch`.

| Case | Fix 1 + 2 (`rate-*`) | With the leak (`leak-*`) |
|---|---|---|
| Step, auto | 1 of 2 crossed | 1 of 3 crossed (0.703); the others reared to 1.334 and 1.569 rad |
| Step, fixed flippers | 0.663 | 0.667 |
| Five-step flight | second step, upright | second step (max z 0.395), then rolled over |
| Up and over | rolled over | stuck at the first riser (pitch 1.18), upright |
| Flat probe, forward / turn | 1.058 m / 1.432 rad | 1.019 m / 1.419 rad |
| Nav2 goal | 0.050 m | 0.020 m |

**Reading.**

- The leak bounds the bias only where the traction gain (40 per m/s per s)
  times the leak time times the slip equals the bias. With the 0.01–0.04 m/s
  contact slip read at rest, that is 0.4–1.0: the full range.
- In `leak-auto-1` the hull was still with both belts at zero, and the bias
  stayed at 0.80 / 0.60.
- The force a still hull carries on a riser is a real holding load, so a
  stronger leak would let it slide back instead.
- The runs part at the rear flippers, not at the integral:
  - In all three, the rear flippers were back-driven from their −0.8 rad
    target as the hull rose (to between −0.31 and +0.06 rad).
  - In the crossing run (`leak-auto-2`) they were back at the commanded
    −0.6 rad about 4 s later.
  - In `leak-auto-1` they went on past zero to +0.51–0.60 rad and stayed
    there for the rest of the run.
  - Throughout, the measured joint effort read only 2–7 Nm. A kp 80 servo
    1.3 rad from its target should be at its 40 Nm cap.

## The drive under load, every step (`far-*`, December 8)

**Diagnostic.** The Isaac runtime now logs, on every physics step while a
flipper is more than 0.5 rad from its target (at most 600 lines per run):

- the target the articulation actually holds (`get_applied_action`);
- the angle, rate and measured effort.

**Run.** The strong-flipper auto step, three times, with no other change.

| Run | Crossed | Logged flipper-steps | Error | Effort (median / max) | Back-driven rate (max) |
|---|---|---|---|---|---|
| far-auto-1 | **yes** (tilt 0.705) | 542 | 0.50–0.76 rad | 5.5 / 24.7 Nm | 2.58 rad/s |
| far-auto-2 | no (0.643) | 450 | 0.50–0.73 rad | 6.6 / 24.0 Nm | 2.21 rad/s |
| far-auto-3 | **yes** (0.713) | 535 | 0.50–0.80 rad | 5.6 / 15.3 Nm | 2.86 rad/s |

**Reading.**

- **The target reaches the drive.** In every logged step the articulation
  held −0.8 rad, the commanded target.
- **The servo law is not delivered under load.**
  - 0.5–0.8 rad short of the target, kp 80 asks for at least 40 Nm (the cap).
  - The drive reported a median of 6 Nm, and never more than 25 Nm.
  - On flat ground the same drive delivered what the law asks
    ([bench](../r107-flipper-servo-bench-2026-12-08/README.md)).
- **The joints exceed their velocity limit.** The back-driven flippers moved
  at up to 2.9 rad/s, against the URDF velocity limit of 0.3 rad/s, which the
  importer authors as the joint's maximum velocity. How PhysX treats a drive
  on a joint that is beyond its maximum velocity is the next question.
- **Crossings.** The auto step was crossed 2 of 3 times here. On Isaac that
  makes 4 of 8 with fixes 1 and 2 (`rate-*` 1/2, `leak-*` 1/3, `far-*` 2/3).
  MuJoCo and Gazebo cross every time.

## Fix 3: the flipper joints' velocity bound (`vmax-*`, December 8)

**Cause.** The Isaac log showed the flipper joints imported with a PhysX
maximum joint velocity of 17.19 deg/s. That is the URDF's
`velocity="0.3"`, the servo's rated speed.

- In MuJoCo and Gazebo that rating limits only how fast the target moves.
  The ROS side already slews the flipper targets at 0.3 rad/s.
- As a PhysX joint bound it also applies to back-driven motion. On the
  riser the flippers moved at up to 2.9 rad/s while the drive reported a
  median 6 Nm (`far-*`).

**Change.** For tracked-vehicle flipper joints, the Isaac runtime authors a
20 rad/s maximum (`FLIPPER_MAX_VELOCITY_DEG_S`) and logs the imported value.

| Case | Fixes 1 + 2 (`rate-*`, `leak-*`, `far-*`) | With fix 3 (`vmax-*`) |
|---|---|---|
| Step, auto | 4 of 8 crossed; tilt 0.63–1.57 rad | **3 of 3 crossed**; tilt 0.309, 0.345, 0.337 rad |
| Step, fixed flippers | 0.663–0.667, not crossed | 0.661, not crossed (as MuJoCo) |
| Five-step flight | first or second step; rolled over in 1 of 2 | first step (max z 0.304), then the policy's hold; upright (roll 0.50) |
| Up and over | stuck or rolled over | three climbs, max z 0.517, then hold; upright (roll 0.56) |
| Flat probe, per simulated second | 0.189 m/s, 0.347 rad/s | 0.188 m/s, 0.342 rad/s |
| Nav2 goal | 0.020–0.050 m | 0.012 m |

**Reading.**

- **The step now goes as on MuJoCo.** The flippers lift the hull onto the
  tread without rearing.
- **No flipper-far lines.** None was logged in any `vmax-*` run, so no
  flipper fell more than 0.5 rad behind its target.
- **Efforts follow the servo law.** For example, 0.28 rad short of its
  target the rear flipper read 19.2 Nm (the law gives 22 Nm).
- **The longer courses are not completed.** The flight and up-and-over
  cases end in the flipper policy's hold, below the heights MuJoCo and
  PyBullet reach.

## Removing fix 2 (`norate-*`, then `final-*`, December 8)

**Test.** The experiment (`run_norate.sh`) built the runtime without the
flipper joint-rate term, with fix 3 kept. The term was then deleted from the
source, together with its URDF helper (`track_drive.joint_frames`) and the
spawner's `flipper_frames`. The confirmation round (`run_final.sh`) ran on
that code.

| Case | Fixes 1 + 2 + 3 (`vmax-*`) | Without fix 2 (`norate-*`) | Final code (`final-*`) | MuJoCo (Nov 21) |
|---|---|---|---|---|
| Step, auto | 3/3, tilt 0.31–0.35 | 2/2, tilt 0.341, 0.339, roll 0.018 | crossed, tilt 0.339 | crossed |
| Step, fixed flippers | 0.661, not crossed | — | 0.664, not crossed | 0.657, not crossed |
| Five-step flight | first step, then hold | **5 steps**, max z 0.937, ledge x 2.58 | **5 steps**, 0.937, ledge x 2.58 | 5 steps, 0.93, ledge x 2.53–2.54 |
| Up and over | three climbs, then hold | **passed**, x 6.0 at 92.7 s | **passed**, 92.6 s | passed, 92.8 s |
| Max roll (flight / over) | 0.50 / 0.56 | 0.027 / 0.051 | 0.027 / 0.068 | 0.02–0.06 / 0.07–0.09 |
| Flat probe, forward / turn | — | — | 1.041 m / 1.457 rad | — |
| Nav2 goal | 0.012 m | — | 0.047 m | — |

**Reading.**

- Without the term, the hull no longer drifts sideways on the treads (flight
  end y −4.04 to −4.08, MuJoCo −4.00), and the roll stays below 0.07 rad.
- The Isaac vehicle now climbs, descends and stops at the ledge as on
  MuJoCo.

## Still open

- **Repeats.** The flight and up-and-over have two Isaac runs each with
  the final law. More repeats belong to validation.
- **Scope.** Fix 1 applies to every Isaac track run, fix 3 to the
  articulated-flipper variants. The fixed-flipper `lab_tracked` probe and
  Nav2 goal still pass.

## Files

- **Scripts.** `run_diag.sh` (`CASE=fixed-diag2` for the second log),
  `run_fix.sh`, `run_effort.sh`, `run_gains.sh`, `run_gains2.sh`,
  `run_joint_rate.sh`, `run_leak.sh`, `run_far.sh`, `run_vmax.sh`, `run_norate.sh`, `run_final.sh`, with `progress*.txt`.
- **Leak patch.** `stopped-bias-leak.patch` (removed from the source).
- **Per case.** `<case>/result.json`, `crossing.json` and `track-log.txt`;
  `result-summary.json` for the course cases.
- **Regression checks.** `fix-probe.txt`, `rate-probe.txt`, `leak-probe.txt`,
  `vmax-probe.txt`, `final-probe.txt`, `fix-nav1-result.json`,
  `rate-nav1-result.json`, `leak-nav1-result.json`, `vmax-nav1-result.json`,
  `final-nav1-result.json`.
- **Hashes.** `runtime-sha256.txt` covers the launch logs, traces and results
  in `robot_lab_runtime/r107-isaac-flipper-step-20261207`.
