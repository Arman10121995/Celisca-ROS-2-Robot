# V13 / R9.2: documented commands and shared experiment manifests (December 19, 2026)

**Status: implemented, experimental.** Code at `7ae8c978`. Two of the three
open V13 items now have tools; release qualification remains.

## Documented commands at a recorded revision

`scripts/check_documented_commands.py` reads every `bash`/`sh`/`console`
block in `README.md`, `docs/*.md` and `docs/tutorials/` (81 documents) and
checks each command against the source tree at that revision:

| Command | Checked against the source |
|---|---|
| `ros2 launch PKG FILE name:=value` | package and launch file exist; every argument name occurs in the file or a launch file it includes |
| `ros2 run PKG EXE`, console scripts | the package's `setup.py`/`CMakeLists.txt` installs the executable; its `--flags` occur in the entry module or the modules it imports |
| `python3 -m MODULE`, `python3 FILE`, `bash FILE`, `./FILE` (also behind `xvfb-run`, `timeout`, `VAR=value`) | the module or file exists; its `--flags` occur in its source |
| `source FILE`, `colcon build --packages-select` | the file or packages exist |
| packages outside `src` | installed on `AMENT_PREFIX_PATH` with that launch file or executable |

**Result at `7ae8c978`, no documents modified:** 260 commands checked, all
pass; 147 lines are not statically checkable and are listed as such: the
standard `source /opt/ros/humble/setup.bash` and `source install/setup.bash`
lines, `ros2 topic`/`service` calls on a running graph, `git`, `cd`,
`export` and command substitutions ([report](documented-commands.json)).

| Kind | Checked, passed |
|---|---|
| `ros2 launch` | 53 |
| `ros2 run` | 60 |
| repository scripts | 77 |
| `source` (repository files) | 59 |
| `python3 -m` | 8 |
| `colcon --packages-select` | 3 |

**Repeated January 1, 2027, at `7924005c`, no documents modified:** 84 documents, 319 commands
checked, all pass; 165 lines are not statically checkable
([report](documented-commands-2027-01-01.json)).

Without `scripts/ssd_env.sh` sourced, one command fails: the
`pointcloud_to_laserscan` converter in the scan-cloud tutorial comes from the
provisioned perception overlay, which that script puts on the path
([unsourced report](documented-commands-unsourced.txt)). The tutorials
already say to source it first.

**What a pass means.** The documented names (packages, launch files and
arguments, executables, scripts, flags) exist at this revision. Nothing was
run, values and placeholders are not checked, and no mission is qualified.
The checker's strictness is tested on a synthetic tree: misspelled arguments,
executables and flags, missing launch files, scripts and packages each fail
([tests](../../../../scripts/test_check_documented_commands.py)).

## One experiment manifest for the GUI and the CLI

`robot_lab_benchmark.replay_manifest` defines
`robot_lab.experiment_manifest.v1`: the exact jobs (command, workload, seed,
budgets, readiness topic) and the source revision it was written at.

- The GUI **Concurrent experiments** queue has **Save queue manifest…** and
  **Load manifest / run.json…**.
- `robot-lab-concurrent` runs manifests, the earlier plain job lists,
  `run.json` files and run folders, and writes a manifest with
  `--write-manifest`.
- A finished job replays with its recorded command (including the applied
  `sim_seed`), workload, seed and budgets, and records `replay_of`.
- Session files named by fleet and aerial jobs (`session:=`) are hashed; a
  changed or missing file is refused.

**Real recorded runs.** The six November 20 gait saved-map runs (three
robots, mapping and navigation) load from their run folder into one manifest
with their recorded commands and workloads
([manifest](replay-gait-saved-map-20261120.json)). Nothing was launched;
whether a replay repeats its outcome is a new measurement.

**Tests** ([output](tests.txt)): manifest round trip, plain lists, unknown or
unbounded jobs refused, run-folder replay, preset hash refusal, and the real
Tk queue under Xvfb saving a GUI manifest and loading a CLI manifest and a
`run.json`; the existing coordinator tests still pass.

## Remaining

- Run every documented command at a recorded revision (this check is static).
- Full release qualification: the robot, map, backend and task gaps in the
  [support matrix](../support-matrix-2026-12-08/README.md).
- The installed GUI picks up the manifest buttons at the next
  `robot_lab_gui`/`robot_lab_benchmark` build.

Reproduce: `bash docs/status/evidence/v13-commands-manifests-2026-12-19/run.sh`.
