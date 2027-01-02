# Robot Lab test tiers and evidence

The [October 9 continuation](status/implementation-continuation-2026-10-09.md)
delivers mobile-task, checked-takeoff and measured-workload candidates plus
click-latch rendering. Installation and focused GUI diagnostics are separate
from physical mission qualification. Later flight clients must call
`/px4/takeoff_check` and await a clear result before `/px4/takeoff`; retain the
existing independent body/flight gates. Nav2 workload contacts/applied seeds
remain unassessed; raw source-bound endpoint results do not qualify all maps.

Updated October 9, 2026. The runner and manifests live in
`scripts/test_tiers.sh`; `scripts/test_fast.sh` adds source compilation and
registry checks. [Current status](status/CURRENT_STATUS.md) records measured
robot work separately from software checks.

## Implementation-first handoff

The current user priority defers test campaigns and physical validation until
initial implementation is in place. Nine changed packages built for the
[October 9 candidates](status/implementation-2026-10-09.md); no new mission,
GUI suite or CI pass is claimed. Validate policy contracts, native Servo/
sequence/object interactions, Stretch sensor/map/Nav2 composition, actual
static drone route tracking, coplanar collision/speed fidelity and two real
concurrent plants after initial implementation. Keep earlier source-specific
results separate and preserve all existing tiers/acceptance requirements.

## Tiers

| Tier | Scope | Environment and limits |
|---|---|---|
| `fast` | Numerical, schema, configuration and source contracts | Plain Python; no shared ROS graph. ROS-import checks belong in integration. |
| `integration` | Xacro, launch, ROS imports and adapter contracts | Source ROS and the installed workspace. Missing optional dependencies/assets have explicit skips. |
| `physics` | Headless real-engine stepping and backend contracts | Optional engines must be installed; missing engines skip explicitly. This is separate from a robot mission. |
| GUI | Actual Tk widgets, command/autofill, selection and layout | Requires a real display or Xvfb; native preview additionally needs OpenGL/GLX. |
| Live mission | Named simulator/robot/world/controller outcome | Isolated ROS/transport, actual truth/sensors, artifacts and owned cleanup. Follow each task's producer. |
| Hardware | Physical robot/device work | Full HIL qualification remains open; software skips are not hardware evidence. |

Three unchanged ROS-import contracts moved from fast into the sourced
integration manifest after the recorded `dc39922` CI failure. The numerical
assertions and required CI failure conditions remain. The current workflow
builds the core workspace, excluding optional `orbslam3`, then runs all three
required tiers and registry validation. Each of these steps runs even if an
earlier one failed, so one run shows every failure.

Every `test_*.py` file belongs in a tier (2027-01-02):

- It goes into `fast` if all its tests run and pass on plain Python, without
  ROS or a built workspace.
- Otherwise it goes into `physics` if it steps MuJoCo or PyBullet, and into
  `integration` if it does not.
- A few tests of a fast file may need ROS. Mark those with
  `@pytest.mark.integration` and list each one in `INTEGRATION_TESTS` as
  `file::test`.
- Tests that need a display, the meshes or files under `/workspace` must skip
  when these are missing. GitHub's checkout has none of them.
- Code under test writes to `$ROBOT_LAB_RUNTIME_ROOT`. Its default is the lab
  host's `/workspace/molar/robot_lab_runtime`; on another host, set it to a
  writable folder first, as the workflow does.
- Two files in one tier must not have the same name; pytest cannot load both.

`scripts/test_test_tiers.py` checks that every file is listed and that the
names differ.

## Run

From the workspace root:

```bash
source scripts/ssd_env.sh
bash scripts/test_fast.sh
bash scripts/test_tiers.sh --list
bash scripts/test_tiers.sh fast
source /opt/ros/humble/setup.bash
source install/setup.bash
bash scripts/test_tiers.sh physics
bash scripts/test_tiers.sh integration
```

For actual GUI checks on this Jetson:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 xvfb-run -a python3 -m pytest -q src/robot_lab_gui/test
```

To check that the commands in the README, `docs/*.md` and the tutorials
still name existing packages, launch files and arguments, executables,
scripts and flags at this revision (static; nothing is run, 2026-12-19):

```bash
source scripts/ssd_env.sh
python3 scripts/check_documented_commands.py --output "$ROBOT_LAB_RUNTIME_ROOT/documented-commands.json"
```

To check that every relative link in the Markdown files points to a file in
git and to an existing heading (a few seconds, 2027-01-02):

```bash
python3 scripts/check_doc_links.py
```

To start each documented `ros2 launch` command, one at a time and without
windows, and check that it comes up and stops cleanly (about an hour for all;
`--only REGEX` selects some, `--list` prints them, 2026-12-25):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/smoke_documented_launches.py --output "$ROBOT_LAB_RUNTIME_ROOT/launch-smoke"
```

A pass means that simulation time (or, for PX4 drones, vehicle odometry) runs
for 10 s, Nav2 is active in `mode:=nav`, no process dies, and nothing is left
15 s after Ctrl-C. It does not show that the mission works. Commands with a
placeholder path are skipped unless `--replace OLD=NEW` gives a real one.

Use the intended sourced/package environment and keep output under
`$ROBOT_LAB_RUNTIME_ROOT`. Build changed packages and compare installed files
with source before mission-producing trials. Run only checks appropriate to
the change; retain failures and declared skips.

## Latest recorded results

| Stage | Result | Evidence |
|---|---|---|
| January 2, 2027 GitHub CI, `1773e672` | Everything passed. Build: 25 packages; fast: 2777 passed, 80 skipped; physics: 475 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53324683398](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53324683398) |
| January 2, 2027 GitHub CI, `baa6995d` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53319022847](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53319022847) |
| January 2, 2027 GitHub CI, `caca878e` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53318115546](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53318115546) |
| January 2, 2027 GitHub daily full run, started by hand, `3ae4da7f` | Everything passed. Build: 25 packages; fast: 2797 passed, 59 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53307588674](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53307588674) |
| January 2, 2027 GitHub CI, `3ae4da7f` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53307576102](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53307576102) |
| January 2, 2027 GitHub CI, `1773a854` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53305279414](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53305279414) |
| January 2, 2027 GitHub CI, `9d09a664` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53291964299](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53291964299) |
| January 2, 2027 GitHub daily full run, `9d09a664` | fast: 2797 passed, 59 skipped; physics: 472 passed, 85 skipped; integration: 1112 passed, 219 skipped, **18 failed**: the workflow had no writable runtime folder (repaired after this run) | [Run 53302111508](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53302111508) |
| January 2, 2027 GitHub CI, `4824dbd9` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53291412860](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53291412860) |
| January 2, 2027 GitHub CI, `3ea669c1` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53287086007](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53287086007) |
| January 2, 2027 GitHub CI, `b10dab0c` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1130 passed, 219 skipped; registry validation passed | [Run 53286097972](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53286097972) |
| January 2, 2027 GitHub CI, `8ca05d31` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1129 passed, 219 skipped; registry validation passed | [Run 53280406598](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53280406598) |
| January 2, 2027 GitHub CI, `25ee702f` | Everything passed. Build: 25 packages; fast: 2776 passed, 80 skipped; physics: 472 passed, 85 skipped; integration: 1129 passed, 219 skipped; registry validation passed | [Run 53277505828](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53277505828) |
| January 2, 2027 GitHub CI, `24db80c1` | Everything passed. Build: 25 packages; fast: 2765 passed, 80 skipped; physics: 468 passed, 84 skipped; integration: 1128 passed, 219 skipped; registry validation passed | [Run 53271041465](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53271041465) |
| January 2, 2027 GitHub CI, `ba8005b1` | Everything passed. Build: 25 packages; fast: 2753 passed, 80 skipped; physics: 451 passed, 84 skipped; integration: 1122 passed, 219 skipped; registry validation passed | [Run 53264129351](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53264129351) |
| January 2, 2027 GitHub CI, `15482b9d` | Everything passed. Build: 25 packages; fast: 2752 passed, 80 skipped; physics: 432 passed, 83 skipped; integration: 1121 passed, 219 skipped; registry validation passed | [Run 53252614350](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53252614350) |
| January 2, 2027 GitHub CI, `dff73b5c` | Build: 25 packages; fast: 2752 passed, 80 skipped; physics: 432 passed, 83 skipped; integration: 1120 passed, 219 skipped, **one failed**; registry validation passed | [Run 53244308766](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53244308766); the failure is `test_centipede_blends_seated_feet_and_spine_only_at_entry` |
| October 8 current fast | 1005 passed, one skip/four integration deselections | October 8 checkpoint publication receipt; software only |
| October 8 current GUI | 104 passed, two PyOpenGL deprecation warnings | Drone mirrored controls, target editing and complete existing GUI suite |
| October 8 core build / physics / integration | 25 packages; 27 physics passed; 147 integration passed under dedicated Xvfb | Desktop integration initially failed compact layout; isolated and full Xvfb repeats pass, original failure retained |
| October 7 local GUI | 94 passed, two PyOpenGL deprecation warnings | [GUI evidence](status/evidence/gui-controls-column-2026-10-07/README.md) |
| Final focused real-Tk layout | Five passed | Same evidence; compact setup access, wide restoration, controls/limits and neutral inputs |
| Preceding local control-column stage | 936 fast passed, one skip/four deselections; 146 integration passed | Exact source stages and logs in the GUI manifest |
| Published `091d388` CI | Core build: 25 packages; fast: 933 passed/four skips/four deselections; physics: 20 passed; integration: 134 passed/12 skips; registry validation passed | [Exact CI report/log hashes](status/evidence/ci-extensions-2026-10-07/README.md) |

Counts differ by source stage and host availability. Keep local display checks,
CI skips and real simulator missions separate. A green build or generic physics
case does not close the full robot/map/mode/backend matrix. Historical test
counts remain in their dated reports. Use [Workflow](WORKFLOW.md),
[the checklist](status/CHECKLIST.md) and [the ledger](status/platform-status.yaml)
for qualification and remaining acceptance.
