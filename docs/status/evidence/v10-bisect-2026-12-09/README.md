# V10: bisect of the Gazebo control round's cross-track rise (December 9–10, 2026)

**Status: measured; inconclusive.**

**The question.** On December 1 the six `control:=` trackers on the Gazebo
`nav_maze` protocol showed a cross-track rise between October 13 (`b8e8ba5`)
and November 22 (`b803693`): **+0.44 cm** mean over 30 paired trials
(paired t 3.3; [analysis](../v10-control-crosstrack-2026-12-01/README.md)).
This bisect looked for the commit that caused it.

**Result.** The bisect named `d6638c11` (November 2, "R10.2: deliver native
and Open-RMF floor transport"). That commit cannot be the cause:

- **It does not touch the run.** It changes only fleet code, the
  `fleet_facility` map and `shared_world.launch.py`, and the single-robot
  control round loads none of them.
- **Its step is noise.** Paired against its parent, its rise is
  0.17 ± 0.15 cm (t 1.1).

**What the data do show.**

- **Steps lean in time.** Commits up to November 2 average **+0.12 cm**
  against October; later commits average **+0.35 cm** (t 2.2).
- **Part of the rise is not code.** The good end itself re-measured at
  +0.125 cm, so part of the December 1 rise comes from the host.
- **The rest is not resolvable at 30 trials per step.** It is about 0.3 cm
  and spread or noisy, and a single commit cannot be resolved at this
  sample size.

## Method (`run_bisect.py`)

- **A separate test clone.** It ran in a local clone,
  `/workspace/molar/bisect/bumperbot_ws`, not the main checkout. The user
  allowed a test repository for this.
- **Per step:**
  1. check out the revision;
  2. fill the git-LFS meshes and maps from the main repository;
  3. build with `colcon --symlink-install` under the physics lock;
  4. run the November 22 round with that revision's own scripts: six
     FollowPath trackers × seeds 11/23/37/41/53, global A*, local pure
     pursuit, Bumperbot, `nav_maze`, Gazebo; 30 trials;
  5. pair every trial with October's using the December 1
     `compare_rounds.py`.
- **Classification.** A step is *bad* when the mean paired change exceeds
  0.22 cm, half the December 1 effect.
- **Step 0.** It re-measured the good end first, to catch a cause outside
  the code.
- **Candidates.** 265 commits touched the run's packages (`PATHS`).
- **Totals.** Nine steps were built and measured; every build succeeded.
  Each step took about an hour (55–90 min); the run took 9 h 15 min on
  December 9.

## Steps, in commit order (`analysis.json`, from `analyze.py`)

| Revision | Date | Mean change vs October | SE | Classified |
|---|---|---|---|---|
| `b8e8ba5` (good end, re-measured) | 10-13 | +0.125 cm | 0.133 | good |
| `37e8c27a` | 10-20 | −0.050 | 0.122 | good |
| `09034dc7` | 10-30 | +0.198 | 0.187 | good |
| `becd45ca` | 11-02 | +0.185 | 0.162 | good |
| `d064eece` | 11-02 | +0.144 | 0.176 | good |
| `d6638c11` | 11-02 | +0.312 | 0.180 | bad (named first bad) |
| `43473387` | 11-02 | +0.315 | 0.158 | bad |
| `1d8b29a8` | 11-03 | +0.410 | 0.162 | bad |
| `88d6aca5` | 11-13 | +0.356 | 0.123 | bad |

**Reading.**

- **Step noise.** The standard error of one step's mean is 0.12–0.19 cm.
  A 0.22 cm threshold therefore misclassifies a step with a true change of
  about 0.1–0.3 cm a quarter to a half of the time.
- **Classifications were consistent.** No step contradicts its neighbours
  in time.
- **No single step stands out.** Neither the means nor the per-controller
  values (in `analysis.json`) show a step that is clear of the noise.
- **Which trackers.** Backstepping and MPC rise most across the steps.
  NMPC stays near or below October here, although it rose on December 1, so
  the per-tracker pattern itself is not stable.
- **Near the boundary.** 16 commits between October 30 and November 3
  touched the run's packages. None is identified.

## Why it stopped here

- **Cost of more resolution.** Resolving a 0.2–0.3 cm step to two standard
  errors needs about four times the trials, roughly 120 per step: about
  4 hours each, for about eight steps (some 30 hours of exclusive host time).
- **Size of the effect.** It is 3 mm of cross-track on a 5–7 cm baseline,
  and the controller ranking was unchanged on December 1.
- **Decision.** The rise is recorded as small and partly environmental,
  with no attributable commit.

## Files

- **Scripts.** `run_bisect.py`, the driver, renamed from `bisect.py` after
  the run because that name shadows Python's standard `bisect` module.
  `analyze.py` regenerates `analysis.json` from the run directory.
- **Results.** `bisect.json`, the driver's state.
- **Runtime.** Per-step bags, logs and `compare.json` are on the SSD under
  `robot_lab_runtime/v10-bisect-20261209`, with the build logs. Their hashes
  are in `runtime-sha256.txt` (bags left out: 270 bags, 1.5 GB in all).
- **The clone.** It stays at `/workspace/molar/bisect/bumperbot_ws`.
