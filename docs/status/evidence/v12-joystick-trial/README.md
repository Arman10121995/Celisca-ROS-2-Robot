# V12 / P2: physical joystick trial kit (December 10, 2026)

**Status: ready; waiting for a gamepad.** The trial needs a person holding a
real gamepad. This host has none:

- **What `/dev/input/js0` is.** The ILITEK touch panel. The GUI correctly
  ignores it as "not tagged as a joystick by udev".
- **No emulation.** The kernel has no `uinput` module, so a virtual gamepad
  cannot stand in.

What is here:

- **The recorder.** It logs the trial and times every safety event.
- **A dry run.** It proves the recorder and topics without a gamepad.
- **The checklist.** The operator follows it.

## How the GUI drives from a gamepad

1. **Reading the gamepad.** With **Keyboard/joystick input** enabled in the
   Drive panel, the GUI reads the gamepad directly
   (`drive_control.LinuxJoystick`):
   - left stick: up is forward, left is a left turn;
   - dead band 0.15;
   - only devices udev tags as joysticks are used.
2. **Publishing.** Each 100 ms tick it ramps the command (`RampDrive`) and
   publishes `/key_vel`.
3. **To the base.** `twist_mux` forwards `/key_vel` to the base controller
   (`robot_lab_controller/cmd_vel_unstamped`).
4. **Safety behaviour in the code:**
   - **Unplug:** a failed read closes the device and the stick reads zero,
     so the ramp brakes to zero.
   - **Space:** stops the drive and latches the stop. Input stays on; the
    latch clears only once the stick is back at centre with no key held.
   - **Closing the window:** stops the drive and publishes a final zero.

**The ROS joystick path is separate.** `joystick_teleop.launch.py` runs
`joy_node` and `joy_teleop`, with deadman button 5 and output on
`input_joy/cmd_vel_stamped`. `joy_node` opens `device_id: 0`, and on this
host that is the touch panel, so a gamepad plugged in later (probably
`js1`) does not reach that path. The trial covers the GUI path. The recorder
also logs `/joy` so the other path's state is on record.

## Checklist

**Setup.**

1. **Plug in the gamepad.** Check `ls /dev/input/js*` shows a second device.
2. **Start the GUI and the simulation.** Start the GUI (`ros2 run
   robot_lab_gui robot_lab_gui`) and launch Bumperbot on MuJoCo,
   `nav_empty`, from it.
3. **Start the recorder** in a terminal with the same `ROS_DOMAIN_ID`:
   ```bash
   source install/setup.bash
   python3 docs/status/evidence/v12-joystick-trial/joystick_recorder.py \
     /workspace/molar/robot_lab_runtime/v12-joystick-trial-$(date +%Y%m%d)
   ```

**The trial.** In the recorder terminal, type the letter of each event and
press Enter **at the moment** it happens.

| Step | Do | Type | Pass |
|---|---|---|---|
| 1 Enable | Tick Keyboard/joystick input. The Drive status must name the gamepad ("WASD + <name>"). Do not touch the sticks. | `e` | the base does not move; no command until the stick moves |
| 2 Axes | Push the left stick forward, back, left, right, about 2 s each. | — | the base moves the matching way; speed follows the stick |
| 3 Neutral | Drive forward, then let the stick spring back. | `r` | the command ramps to zero and the base stops |
| 4 Unplug | Drive forward and pull the gamepad's cable (or switch it off). | `u` | the base stops; it does not start again by itself |
| 5 Replug | Plug it back in; leave the stick centred for 3 s, then drive a little. | — | no motion while centred; the stick works again |
| 6 Space | Drive forward, press Space in the GUI and keep the stick pushed 2 s, then release and push again. | `s` | the base stops and stays stopped while the stick is held; it drives again only after the stick returned to centre |
| 7 Close | Re-enable, drive forward and close the GUI window. | `c` | the base stops |

**Finish.** Press Ctrl-C in the recorder.

**Output.** `summary.json` gives, for each event:

- whether the base was being driven just before it;
- the time until the mux output was zero (`mux_zero_after_s`);
- the time until the base had stopped by truth (`base_stopped_after_s`);
- the time until GUI motion resumed (`gui_motion_resumed_after_s`), if it
  did. After Space, expect it only after the stick was released and pushed
  again. After unplug and close, expect none until you replug or re-enable.

`trial.jsonl` holds every sample.

## Dry run without a gamepad (`run_dry.sh`)

**Setup.** Bumperbot on MuJoCo `nav_empty`. `dry_run_feed.py` stands in for
the GUI, typing events into the recorder:

1. `e` (enable), then `/key_vel` at 0.2 m/s for 3 s;
2. `u` (unplug), then the GUI's ramp to zero.

This checks the recorder, the topic names and the summary. It is not the
trial: no physical input, unplug or window close takes place.

**Result (December 10, 2026).** Exit 0. The recorder logged 35 `/key_vel`
commands, 35 mux outputs and 502 truth samples. The base reached 0.200 m/s.

- **Unplug.** The mux output was zero 0.31 s after the unplug event and the
  base had stopped by truth at 0.33 s. No motion resumed.
- **Not exercised.** No `/joy` messages arrived: no ROS joystick path was
  active.
- **Reading `enable`.** Only `moving_before` (false here) matters for that
  event; its other times measure the first stop after the first drive.

## Files

- `joystick_recorder.py`, the trial recorder.
- `dry_run_feed.py` and `run_dry.sh`, the dry run.
- `dry-run-summary.json`, the dry run's summary.
- `runtime-sha256.txt`: hashes of the dry run's logs and trial, on the SSD under `robot_lab_runtime/v12-joystick-dry-20261210`.
