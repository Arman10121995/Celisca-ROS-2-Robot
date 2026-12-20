# R5.9 / I6: the Stretch 3 measures the held block with its gripper D405 before the place (December 20, 2026)

**Status: implemented, experimental.** Camera fetches in `mobile_fetch_lab` passed 3/3 on PyBullet and 3/3 on
Isaac in Display mode. In the walled lab with Nav2 transit they passed once on Isaac and 3/3 on PyBullet after a fix.

**PyBullet Nav2 before the fix.** The first three PyBullet Nav2 attempts failed:
- **Nav2 abort.** One aborted in the loaded transit, before the new phase ran.
- **Held fit rejected.** In two, a finger hid 5-6 mm of the held block's top face, and the held fit rejected every
  frame. The fit now anchors such a face at its open edge (below).

**What changed.** In camera mode the place used to come from the block's planned offset in the jaws. The
December 20 camera round placed two PyBullet blocks 7-10 mm off the plan, because the carry slid them in the jaws
([earlier round](../r59-stretch-grasp-2026-12-19/README.md#camera-object-poses-33-pybullet-33-isaac-and-with-nav2-on-each-resultsfetch-rgbd)).
Now a `held_look` phase measures the held block again at the drop table, before the place is planned:

- **The camera.** The Stretch 3 gripper D405 is the URDF bridges' new wrist camera.
  - **Settings.** It is declared in `sensor_config` as `wrist_camera_*`: the source frame
    `gripper_camera_color_optical_frame`, 424x240, 87 deg, 0.07-2 m, 5 Hz.
  - **Topics.** It publishes on `/wrist_camera/{rgb,depth}/...`.
  - **Rendering.** PyBullet renders it from the head camera's mirror client. Isaac gives it its own render product,
    paused (`hydra_texture.set_updates_enabled`) until something subscribes. Both render it only for subscribers.
- **The fit.** The same three-frame rule as the head look, using `estimate_primitive(held=True)`.
  - **Image edge.** For a held object only the top face must lie inside the image; its sides may run past the edge.
  - **Hidden edge.** A top face cut short on one side by something nearer the camera (a finger) is anchored at its
    open edge with the known size. Each end's missing strip is checked in the image: nearer depth means hidden.
    The receipt records `hidden_top_edge_m`.
- **The grasp.** `pick_place.held_look.grasp_raise_m: 0.035` grips 35 mm above the block's centre in camera mode
  (`plan_pick(grasp_raise=...)`). Gripped at its centre, the block's top face sits at the edge of the D405 frame and
  is cut off.
- **The place.** It is planned from the measured offset on the measured tool. An offset change above 30 mm stops
  the task (`HELD_LOOK_MAX_CORRECTION`). Truth still judges every stage, and the receipt records the true offset.

## Offline check before the change (`analysis/d405_probe.py`)

**Setup.** A PyBullet render of the installed Stretch 3 with the gripper pointing down, the jaws at the measured
grasp opening (0.118 rad) and the 40 x 40 x 150 mm block in them. The fit used the lab estimator at 424x240.

| Block in the jaws | Result |
|---|---|
| Centre at the tool point (the December grasp), also shifted 7 mm | rejected: the top face, nearest the camera, runs off the lower image edge |
| 20-65 mm below the tool point, also shifted 7 mm in either horizontal axis | 0.4-0.6 mm from the rendered block, both wrist rolls |

The held and plain modes give the same results here ([held](results/probe/held.json),
[plain](results/probe/whole.json)): once the block sits lower in the jaws, all of it is in view. Re-run on the
installed model and the committed estimator.

## Results (`results/`)

| Run | Head look error (mm) | Held fit error (mm) | Frames | Held look (s) | Planned offset vs true (mm) | Measured offset vs true (mm) | Correction (mm) | Placed vs plan (mm) | Task (s) |
|---|---|---|---|---|---|---|---|---|---|
| PyBullet 1 | 0.0 | 2.1 | 3 | 2.5 | 0.4 | 2.1 | 2.4 | 3.8 | 126 |
| PyBullet 2 | 0.0 | 2.1 | 3 | 2.5 | 0.4 | 2.1 | 2.4 | 4.2 | 126 |
| PyBullet 3 | 0.0 | 2.1 | 3 | 2.4 | 0.4 | 2.2 | 2.4 | 4.0 | 126 |
| Isaac 1 | 1.9 | 1.5 | 3 | 2.1 | 2.2 | 1.6 | 1.3 | 2.4 | 154 |
| Isaac 2 | 2.1 | 1.2 | 3 | 2.2 | 3.0 | 1.2 | 2.8 | 2.2 | 154 |
| Isaac 3 | 1.5 | 0.6 | 3 | 2.4 | 1.9 | 0.6 | 1.9 | 0.4 | 154 |
| Isaac, walled lab, Nav2 | 2.2 | 1.6 | 3 | 2.6 | 2.3 | 1.6 | 1.9 | 2.9 | 172 |
| PyBullet, walled lab, Nav2, 4 | 0.6 | 0.3 | 3 | 2.3 | 1.5 | 0.4 | 1.8 | 2.6 | 156 |
| PyBullet, walled lab, Nav2, 5 | 0.4 | 4.7 | 3 | 2.5 | 1.3 | 4.7 | 3.8 | 4.9 | 144 |
| PyBullet, walled lab, Nav2, 6 | 0.6 | 4.4 | 3 | 2.5 | 0.5 | 4.3 | 3.8 | 6.4 | 150 |

- **Columns.** The offsets are the block's centre on the measured tool in the table plane, at the held look.
  "Planned" is the grasp-time plan the place used before; "measured" is the D405 fit. The PyBullet 1 run is
  `results/pybullet-smoke`.
- **Checks.** Every run refused `cmd_vel` while the arm moved and an arm target during the loaded carry, kept the
  base still in arm phases, released without motion and verified withdrawal.
- **No rejected frames.** In these runs the held look took 2.1-2.6 s, and no D405 frame was rejected.
- **Walled runs 4-6.** These ran after the hidden-edge fix. They do not record whether it was used: the
  `hidden_top_edge_m` receipt field was added afterwards. Their Nav2 legs ended with localization 2.4-7.6 cm off
  truth.

## Reading

- **Isaac.** The measurement was closer to the truth than the plan in every run: 0.6-1.6 mm against 1.9-3.0 mm.
  The block landed 0.4-2.9 mm from the plan (December 20: 1.5-2.2 mm).
- **PyBullet: no slip this time.** The carry did not slide the block in these runs: the plan stayed within 0.4 mm
  of the truth.
- **PyBullet: a steady fit bias.** The D405 fit sits 2.1 mm off along the jaws' closing axis in every run, which
  made the place 3.8-4.2 mm off. The December 20 camera runs without the held look placed 1.4, 2.2 and 10.2 mm off.
- **PyBullet Nav2.** In the walled lab the held fit was 0.3, 4.7 and 4.4 mm from truth, against a plan 0.5-1.5 mm
  from it. The block landed 2.6-6.4 mm from the plan (December 20 walled camera run: 7.7 mm).
- **What the held look gives.** The place is now as good as the camera's fit, 0.3-4.7 mm here, whatever the jaws do
  during the carry. Before, the error was as large as the slip. When the block does not slip, the fit is often
  worse than the plan.
- **Not shown.** The 7-10 mm slip itself did not recur, so a large correction was not exercised live. The offline
  check covers 7 mm shifts. Whether the higher grip or chance prevented the slip is not established.

## Nav2 in the walled lab on PyBullet: failed once, before the held look

- **The failure.** Nav2 aborted the loaded leg (`results/pybullet-1-walled`, status 6) after 19 s.
  - It drove the base from the 1.0 m back-off toward the gap beside the pickup table.
  - A recovery backed it into the table's inflation.
  - The planner then refused every plan: "Starting point in lethal space".
  - AMCL was 5 cm off truth.
- **Not the held look.** The phase never ran, and the change does not alter the loaded 2D footprint.
- **The same pass on December 20.** The passing walled run paused at the same place before it got through.

### The repeats and the hidden-edge fix

- **Repeats 2 and 3.** Nav2 delivered the loaded base both times, then the held look rejected all 49-50 D405 frames:
  "Visible rectangle does not match known box dimensions".
  - **Why.** The block sat 2-5 mm further along the jaws than in the Display runs, and one finger hid 5.3-6.0 mm of
    its top face. The face measured 40.0 x 34.1 mm and 40.0 x 34.8 mm.
  - **Outcome.** The task stopped before the place, with the block still held.
- **The saved frames.** The node keeps each failed look's synchronized inputs. Replayed with the hidden-edge
  completion, they fit 0.8 mm and 1.8 mm from the block's true pose
  ([frames](results/pybullet-2-walled/), [frames](results/pybullet-3-walled/)).
- **After the fix.** Three fresh runs passed (rows 4-6 above).
- **Quiet host.** A one-second unit test of the fix ran during repeat 3. That run still used the installed estimator,
  without the fix.

## Source identity

- **Revision.** Every run is HEAD `4ed574ae` plus the same worktree diff. The pick node sha256 is `9a1653a7` and the
  planner `7379ca82` (`pick-node-worktree-diff.sha256` in each result).
- **Later changes.** Walled runs 4-6 also had the installed `rgbd_boxes.py` with the hidden-edge completion. The
  committed node adds only the `hidden_top_edge_m` receipt field after the round.
- **Codex's uncommitted work.** Codex's uncommitted F100 work in the adapter, bringup, GUI and map files was in the
  worktree.
  - It touches the pick node only in `_pick_standoff`, gated on an F100 key.
  - It touches the symlinked launch file only for the Harmonic F100 display and the pick-place Nav2 timer.
- **Model.** Installed as `asset_hello_stretch3/48cafe1d...`, re-provisioned with the wrist camera; the URDF is
  unchanged from `409ce138`.

## Limits

- **One fixture.** One block size (40 mm), one colour and one fixture.
- **The top face.** The fit needs the top face upright and either whole or hidden on one side by at most 40 %.
- **Accuracy.** Two PyBullet fit errors (4.4-4.7 mm) were larger than the slip they corrected. The PyBullet
  Display-run bias along the closing axis (2.1 mm) is unexplained.
- **Nav2 on PyBullet.** It failed once in six tries in the loaded transit beside the pickup table.
- Isaac renders the D405 only while it is requested. The head camera renders as before.

## Files

- `run_fetch.sh`, `queue.sh`: the runner and the queue, as run (`progress.txt` is the run log, including the
  rebuild before runs 4-6).
- `analysis/d405_probe.py`: the offline render.
- `results/<run>/`: `report.json`, `receipt.json`, `exit.txt`, `revision`, `pick-node-worktree-diff.sha256`.
  The launch logs and worktree diffs are on the SSD under `robot_lab_runtime/r59-stretch-held-look-20261220`, with
  hashes in `runtime-sha256.txt`.
