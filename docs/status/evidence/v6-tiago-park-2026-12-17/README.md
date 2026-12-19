# TIAGo parked wheel control in Isaac Sim

**December 18 correction. All three December 17 deliveries failed during
base withdrawal.** The original checker tested the block after the arm
retreated. The block was upright then. The [remaining trace samples](clearance-audit.json)
show it falling onto its side while the chassis backed up. Its center
moved 113–114 mm in each trial and fell from 575 to 520 mm above the floor.
The early success flags below are historical. The lift, carry and
interlock measurements remain valid for those phases. The same audit of
the F100 Harmonic trial (`force`) showed no movement at the recorded
precision. The new checker watches translation and rotation through
the final base stop. TIAGo now requests 150 mm of vertical retreat.

The same [audit of 14 older traces](historical-audit.json) from MuJoCo
and PyBullet found 111–120 mm of motion in each case. Those trials cover
straight-line and Nav2 transit, and both camera and simulator poses.
In all 14 the final block center was near 520 mm instead of 575 mm.
The head-camera estimates, approach, lift and Nav2 phases can still
be inspected separately. The old runs do not establish a stable delivery.

The [new camera-guided deliveries](../r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries)
include measurements through the final base stop.

The [two November 22 repeats](november22-audit.json) also ended with
their blocks at 520 mm. These are separate from the 14 traces above.

All December 17 TIAGo runs used the installed PAL TIAGo in Display on `mobile_fetch_lab`
and retained the original caster friction of 0.01. The position loop
records the two wheel angles once both target rates are zero and both
measured wheel speeds are below 0.05 rad/s. The correction passes through
the ordinary velocity drives. A drive or turn command immediately releases
both anchors. No base pose or velocity is written into the simulation.

## Original solver settings

The first trial limited the correction to 0.04 rad/s. With no input
the chassis moved 60.22 mm in 120 seconds. That is essentially the
[December 9 baseline](../v6-tiago-caster-2026-12-09/README.md).
The separate keyboard drive probe measured 301.7 mm forward and 0.7047 rad
of rotation. These two probes ran for wall-clock intervals.

In the fetch trial, the controller released the wheels during approach
and reacquired both after docking. The corrections reached their cap.
During closure the object moved from (1.4504, −0.0002) to (1.4700, 0.0029) m.
The wrist missed its target by 0.0238 rad at timeout and the grasp never
advanced to lift.

## More precise wheel and contact solving

The next two trials kept the 0.04 rad/s correction cap and requested
32 position and 8 velocity iterations on the articulation root.

* With the original arm gains the block shifted about 1.5 mm during
  closure. The wrist still missed its target by 0.0240 rad and lift
  remained inhibited.
* With four times the original wrist stiffness and double its damping,
  close passed in 2.22 seconds. The block rose from 0.5750 to 0.6746 m.
  The loaded wrist missed its target by 0.0116 rad and the executor
  declined to drive with the payload. This is a physical lift but a
  failed task.

The joint effort, speed and position limits stayed at their original
values. The arm still has to settle within 0.010 rad.

## Loaded delivery

For the next run we used eight times the original wrist stiffness and
half the jaw stiffness, with damping scaled by the square root of the
stiffness ratio. At 20 mm of finger deflection each 400 N/m drive
requests about 8 N. The source motor limits and the original measured
settling tolerance stay in force.

The first delivery with these settings (`tiago-grip`) completed in
120.32 s. The lift measured 99.3 mm with 0.5 mm hold drift. Maximum
drift during carry was 5.3 mm. After release the block was stationary,
upright and inside the table at (0.4460, 2.0414, 0.5750) m. The robot
drove clear.

The overall checker result for that run remains **failed**. The drive
probe saw no displacement during arm motion. The head probe never ran
because it expected the text "Phase carry" while waypoint progress had
already replaced it. The revised checker waits for the structured carry
stage, more than 100 mm of travel and a measured speed above 0.03 m/s.
It requires a fresh rejection of the head command and checks peak motion
throughout both observation windows.

## Corrected interlock check and GUI delivery

The repeat with both probes completed in 120.26 s. The base moved at
most 0.0361 mm under a velocity command during arm motion. After 100.7 mm
of carry travel at a measured 0.1335 m/s, the controller explicitly
rejected a head target. Peak head motion was 0.0000323 rad. The checker
received fresh feedback during both probes. The lift was 99.5 mm, hold
drift 0.5 mm and maximum carry drift 4.7 mm. The robot placed the block
upright on the table and drove clear.

The [normal GUI run](isaac-gui-fetch.json) completed in 174.61 s.
Lift was 99.3 mm, with no measurable hold drift at the reported precision
and 4.8 mm peak carry drift. The block settled at (0.4477, 2.0444, 0.5750) m
inside the table footprint. TIAGo backed away to (0.4623, 0.8310) m.
The launcher returned zero. During teardown a final FIFO message tried
to publish after ROS had closed. This run predates the shutdown fix.

Both runs used the simulator object pose and direct drive in Display.
They do not measure camera perception or Nav2. The JSON files omit the
high-rate traces. The manifest records the raw file locations and hashes.

## Reproduction

Run in a sourced workspace with Isaac Sim and the PAL profile installed.
Use the same [park and drive probes](../v6-tiago-caster-2026-12-09/)
or the fetch checker below. Record the solver settings in the launch log.

```bash
source scripts/ssd_env.sh
ROS_DOMAIN_ID=117 python3 scripts/run_with_launch.py \
  --log "$ROBOT_LAB_RUNTIME_ROOT/tiago-fetch-$(date +%s).log" \
  --warmup 40 --timeout 820 \
  --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" \
  -- python3 scripts/arm_pick_place_check.py --robot asset_pal_tiago \
  --object fetch_block --support drop_table --probe-interlock

ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=161 xvfb-run -a \
  python3 scripts/qualify_urdf_arm_gui.py --experimental --simulator isaac \
  --robot asset_pal_tiago --map mobile_fetch_lab \
  --pick-place fetch_block drop_table --task-timeout 460 \
  --output "$ROBOT_LAB_RUNTIME_ROOT/tiago-gui-$(date +%s)"
```

[Measurements and raw file checksums](results.json).
