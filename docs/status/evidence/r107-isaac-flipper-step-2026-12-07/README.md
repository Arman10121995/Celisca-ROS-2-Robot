# R10.7: why the Isaac tracked vehicle reared at the step, and two fixes (December 7, 2026)

**Status: implemented, experimental; the climb is not qualified.**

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

## Still open

- **Bias wind-up while wedged.** In the failed `rate-auto-2`, the bias again
  wound to 1.0 once the hull was wedged against the riser with the flippers
  back-driven. A small contact-velocity offset remains at rest, and the
  integral has no leak.
- **Up-and-over roll-over.** Not analysed.
- **Next.** A leak or a stopped-command freeze for the traction integral,
  compared on MuJoCo first. Then repeats of the step, flight and over cases.
- **Scope.** Only the articulated-flipper variants on Isaac use fix 2. Fix 1
  applies to every Isaac track run. The fixed-flipper `lab_tracked` probe and
  Nav2 goal still pass.

## Files

- **Scripts.** `run_diag.sh` (`CASE=fixed-diag2` for the second log),
  `run_fix.sh`, `run_effort.sh`, `run_gains.sh`, `run_gains2.sh`,
  `run_joint_rate.sh`, with `progress*.txt`.
- **Per case.** `<case>/result.json`, `crossing.json` and `track-log.txt`;
  `result-summary.json` for the course cases.
- **Regression checks.** `fix-probe.txt`, `rate-probe.txt`,
  `fix-nav1-result.json`, `rate-nav1-result.json`.
- **Hashes.** `runtime-sha256.txt` covers the launch logs, traces and results
  in `robot_lab_runtime/r107-isaac-flipper-step-20261207`.
