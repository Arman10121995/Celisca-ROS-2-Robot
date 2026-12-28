#!/usr/bin/env python3
"""Mobile-arm page driven through the real Tk launcher on a live simulation.

Selects a profile whose articulation declares ``panel: arm`` (default: the
myAGV Pro + myCobot Pro630), launches it with the launcher's own Run path
(headless simulator), then through the page's widgets: Apply on joint 1,
a Jog on joint 2, Home, and Stop part-way through a long move.  Each step is
judged on the measured joint state the plant publishes. Requires DISPLAY or
xvfb-run, a sourced workspace, and one simulation at a time.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import time

from xwd_capture import screenshot
from pick_place_receipt import (
    laser_arm_plans_verified, loaded_nav2_outcome, localized_fetch_verified, matches_request, withdrawal_verified)
from robot_lab_gui.launcher import SimulationLauncherGui
from robot_lab_gui.urdf_arm_controls import POSE_SOURCE_LABELS


def pick_place(app, page, args, report, press, settle, until, pump, screenshot):
    """Home, then one pick and place through the page's own widgets."""
    home = app._robot_config()['articulation']['home']
    press(page.home_button)
    settle(home, 'home', 60.)
    until(lambda: page.pick_fresh() and page.pick_state.get('truth_age_s') is not None, 60,
          'pick-and-place workflow and measured free-object feedback')
    for value, key in zip(args.pick_place, ('objects', 'supports'), strict=True):
        available = page.pick_state.get(key) or []
        if value not in available:
            raise ValueError(f'{value!r} is unavailable in {key}: {", ".join(available)}')
    page.pick_object.set(args.pick_place[0])
    page.pick_support.set(args.pick_place[1])
    if args.pose_source != 'truth':
        if args.pick_place[0] not in page.pick_state.get('rgbd_objects', []):
            raise ValueError('RGB-D target is unavailable for this robot and world')
        page.pick_source.set(POSE_SOURCE_LABELS[args.pose_source])
    previous = json.dumps(page.pick_state.get('last_result'))
    until(lambda: page.pick_run_button.instate(['!disabled']), 60 if args.mode == 'nav' else 20,
          'Run pick / place enabled')
    press(page.pick_run_button)
    until(lambda: page.pick_state.get('phase') == 'executing'
          or json.dumps(page.pick_state.get('last_result')) != previous, 30, 'task started')
    if page.pick_state.get('phase') != 'executing':
        report['pick_place'] = dict(result=page.pick_state.get('last_result'), page_status=page.pick_status.get())
        return
    deadline = time.monotonic() + args.task_timeout

    def finished():
        return (page.pick_state.get('phase') == 'idle'
                and json.dumps(page.pick_state.get('last_result')) != previous)

    if page.pick_state.get('mobile'):
        # A fetch drives first: photograph it carrying, mid-route.
        until(lambda: page.pick_state.get('stage') == 'carry' or finished(),
              max(0., deadline - time.monotonic()), 'carrying or task finished')
        if not finished():
            pump(12.)
            if not finished():
                screenshot(args.output / 'carrying.png')
                pump(1.)
    else:
        pump(8.)
        screenshot(args.output / 'carrying.png')
        pump(1.)
    if not finished():
        until(finished, max(0., deadline - time.monotonic()), 'task finished')
    result = page.pick_state.get('last_result') or {}
    report['pick_place'] = dict(result=result, page_status=page.pick_status.get())
    screenshot(args.output / 'placed.png')
    report['passed'] = bool(report['page_selected'] and matches_request(result, *args.pick_place, args.pose_source))
    if page.pick_state.get('mobile') or result.get('mobile'):
        report['withdrawal_verified'] = withdrawal_verified(result)
        report['passed'] = report['passed'] and report['withdrawal_verified']
    if args.mode == 'nav':
        report['loaded_nav2_outcome'] = loaded_nav2_outcome(result)
        report['passed'] = report['passed'] and report['loaded_nav2_outcome'] is not None
        mobile = app._robot_config().get('pick_place', {}).get('mobile') or {}
        if mobile.get('nav_table_laser'):
            report['localized_fetch_verified'] = localized_fetch_verified(result)
            report['passed'] = report['passed'] and report['localized_fetch_verified']
            if result.get('pose_source') == 'rgbd':
                report['laser_arm_plans_verified'] = laser_arm_plans_verified(
                    result, dock_base_z=mobile.get('dock_base_z_m'))
                from robot_lab_utils.fetch_receipt import camera_footprint_verified, encoder_carry_verified
                report['camera_footprint_verified'] = camera_footprint_verified(result)
                report['encoder_carry_verified'] = encoder_carry_verified(result)
                report['passed'] = (report['passed'] and report['laser_arm_plans_verified']
                                    and report['camera_footprint_verified'] and report['encoder_carry_verified'])


def bench_joints(page, report, joint, press, settle, until, pump):
    """Measure direct elbow controls and each continuous roll through Tk."""
    profile = page.arm()
    if not profile.get('fixed_base') or joint not in profile['joints'] or joint in page.rate_names:
        raise ValueError('Select an independent position joint on a fixed-base arm')
    until(page.ready, 10., 'feedback after screen capture')
    channel = page.channels()[joint]
    if channel['units'] != 'rad':
        raise ValueError('Choose a rotary position joint on the bench')
    low, high = channel['limits']
    start = channel['measured']
    step = min(.15, .09 * (high - low))
    sign = 1 if high - start >= start - low else -1
    goal = start + sign * step
    if step < .05 or not low <= goal <= high:
        raise ValueError('Insufficient travel for the bench jog')
    page.step.set(step)
    page.target_vars[joint].set(start)
    press(page.jog_buttons[joint, sign])
    settle({joint: goal}, 'bench jog', tolerance=min(.03, step / 3))
    press(page.home_button)
    settle({joint: profile['home'][joint]}, 'bench Home')

    rolls = report['rolls'] = []
    for name in page.rate_names:
        speed = min(.3, page.channels()[name]['max_velocity'])
        run = dict(joint=name, samples=[])
        rolls.append(run)
        for rate in (speed, 0., -speed, 0.):
            if rate:
                page.target_vars[name].set(rate)
                press(page.apply_buttons[name])
            else:
                press(page.zero_rates)
            expected = dict.fromkeys(page.rate_names, 0.)
            expected[name] = rate
            until(lambda: page.ready() and all(page.channels()[n]['target'] == v
                                                for n, v in expected.items()), 5., 'roll target echo')
            pump(.5)
            if not page.ready():
                raise RuntimeError('Lost feedback before roll measurement')
            generation = page.state['plant_id']
            before = page.channels()[name]['measured']
            t0 = page.state['state_monotonic']
            pump(2.)
            if (not page.ready() or page.state['plant_id'] != generation
                    or any(page.channels()[n]['target'] != v for n, v in expected.items())):
                raise RuntimeError('Roll command interrupted')
            dt = page.state['state_monotonic'] - t0
            if dt < 1.5:
                raise RuntimeError('Insufficient fresh roll samples')
            after = page.channels()[name]['measured']
            actual = (after - before) / dt
            passed = .1 < actual / rate < 1.1 if rate else abs(actual) < .01
            run['samples'].append(dict(command_rad_s=rate, start_rad=before, end_rad=after,
                                       wall_s=dt, measured_rad_s=actual, passed=passed))
            if not passed:
                press(page.stop_button)
                raise RuntimeError(f'{name} measured {actual:.4f} rad/s for {rate:.3f} rad/s')
    # Stop while moving back out from Home and require a new command ID.
    home = page.channels()[joint]['measured']
    far = high - step / 2 if high - home >= home - low else low + step / 2
    page.target_vars[joint].set(far)
    press(page.apply_buttons[joint])
    until(lambda: page.ready() and abs(page.channels()[joint]['measured'] - home) > .025,
          10., 'moving before Stop')
    generation = page.state['plant_id']
    press(page.stop_button)
    until(lambda: page.ready() and page.state['holding'] and page.state['plant_id'] != generation,
          10., 'fresh revoked command after Stop')
    pump(.5)
    held = page.channels()[joint]['measured']
    current = page.state['plant_id']
    pump(2.)
    drift = abs(page.channels()[joint]['measured'] - held)
    stopped = (page.ready() and page.state['holding'] and current == page.state['plant_id']
               and drift < .02 and abs(held - far) > .05
               and all(page.channels()[n]['target'] == 0. for n in page.rate_names))
    report['stop'] = dict(joint=joint, held_rad=held, target_rad=far, drift_rad=drift, passed=stopped)
    if not stopped:
        raise RuntimeError('Stop failed to hold the selected joint')
    press(page.home_button)
    settle({joint: profile['home'][joint]}, 'bench Home after Stop')
    report['passed'] = bool(report['page_selected'] and len(report['rows']) == len(profile['joints']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='asset_elephant_myagv_pro_pro630')
    parser.add_argument('--simulator', default='pybullet')
    parser.add_argument('--map', default='nav_empty')
    parser.add_argument('--mode', default='display', choices=('display', 'nav'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--experimental', action='store_true', help='allow the selected profile’s experimental workflow')
    parser.add_argument('--pose-source', choices=('truth', 'rgbd'), default='truth',
                        help='object pose source used by --pick-place')
    task = parser.add_mutually_exclusive_group()
    task.add_argument('--pick-place', nargs=2, metavar=('OBJECT', 'SUPPORT'),
                        help='instead of the joint steps: Home, then Run pick / place of OBJECT onto SUPPORT '
                             'through the page (R5.7), judged by the node\'s truth checks')
    task.add_argument('--bench-joint', metavar='JOINT',
                      help='jog a fixed-base rotary joint, exercise each roll and check Stop and Home')
    task.add_argument('--gripper-presets', action='store_true',
                      help='use Open and Close and measure the leader and its linked followers')
    task.add_argument('--flange-offset', type=float, nargs=3, metavar=('DX', 'DY', 'DZ'),
                      help='plan and execute this offset in metres from the measured source flange')
    parser.add_argument('--task-timeout', type=float, default=600.,
                        help='wall seconds for one pick/place or fetch task (a slow simulator needs more)')
    args = parser.parse_args()
    if args.pose_source != 'truth' and not args.pick_place:
        parser.error('--pose-source requires --pick-place')
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(robot=args.robot, simulator=args.simulator, map=args.map, mode=args.mode,
                  experimental=args.experimental, steps=[], passed=False)
    if args.pick_place:
        report['request'] = dict(object=args.pick_place[0], support=args.pick_place[1],
                                 pose_source=args.pose_source, wall_timeout_s=args.task_timeout)
        report['task_stages'] = []
    app = SimulationLauncherGui()
    page = app.urdf_arm_controls
    started_at = time.monotonic()

    def update():
        app.update()
        if not args.pick_place or not page.pick_state:
            return
        stage = {key: page.pick_state.get(key) for key in ('phase', 'stage', 'drive_phase')}
        if report['task_stages'] and all(
                report['task_stages'][-1][key] == value for key, value in stage.items()):
            return
        stage.update(wall_seconds=round(time.monotonic() - started_at, 2),
                     message=page.pick_state.get('message'),
                     last_completed=page.pick_state.get('last_completed'))
        report['task_stages'].append(stage)
        with (args.output / 'task-stages.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(stage) + '\n')

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            update()
            time.sleep(.02)

    def until(predicate, seconds, label, *, require_launch=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            update()
            if predicate():
                return
            if require_launch and app.process is not None and app.process.poll() is not None:
                raise RuntimeError(f'Run exited while waiting for {label} (code {app.process.returncode})')
            time.sleep(.05)
        raise TimeoutError(label)

    def measured():
        return {name: channel['measured'] for name, channel in page.channels().items()}

    def press(button):
        # A screenshot blocks the Tk loop for ~1 s: the page treats its feedback
        # as stale and the plant's watchdog holds (heartbeat absent), so each
        # screenshot is followed by a pump and each press by a readiness wait.
        if button is not page.stop_button:
            until(page.ready, 10, 'fresh feedback before ' + button.cget('text'))
        state = str(button.state())
        button.invoke()
        report['steps'].append(dict(pressed=button.cget('text'), button_state=state, page_status=page.status.get()))

    def settle(targets, label, seconds=30., tolerance=.03):
        start = time.monotonic()
        sim_start = (page.state or {}).get('grip_contacts', {}).get('sim_time_s')
        try:
            until(lambda: page.ready() and all(abs(measured()[n] - v) < tolerance for n, v in targets.items()), seconds, label)
        except TimeoutError:
            state = page.state or {}
            sim_end = state.get('grip_contacts', {}).get('sim_time_s')
            report['settle_timeout'] = dict(step=label, targets=targets, wall_seconds=round(time.monotonic() - start, 2),
                sim_seconds=round(sim_end - sim_start, 4) if sim_start is not None and sim_end is not None else None,
                actuator_status=state.get('status'), fault=state.get('fault'),
                channels={name: {key: channel.get(key) for key in ('target', 'reference', 'measured')}
                          for name, channel in page.channels().items() if name in targets})
            raise
        report['steps'].append(dict(step=label, targets=targets, settled_s=round(time.monotonic() - start, 2),
                                    measured={n: round(v, 4) for n, v in measured().items()}))

    try:
        app.robot_var.set(args.robot)
        app.simulator_var.set(args.simulator)
        app.mode_var.set(args.mode)
        app.map_var.set(args.map)
        app.gui_var.set('false')
        app.experimental_assets_var.set(args.experimental)
        app._update_from_selection()
        app.update()
        report['page_selected'] = app.control_notebook.select() == str(page)
        report['rows'] = [child.cget('text') for child in page.joint_frame.winfo_children()]
        app.show_tab('Mobile arm')             # the Launch workspace, this page raised
        report['command'] = app.command_var.get()
        requested = dict(robot=args.robot, simulator=args.simulator, map=args.map, mode=args.mode)
        resolved = dict(robot=app.robot_var.get(), simulator=app.simulator_var.get(),
                        map=app.map_var.get(), mode=app.mode_var.get())
        if resolved != requested:
            raise RuntimeError(f'GUI selected {resolved}, requested {requested}')
        profile = app._robot_config()
        if not profile or not report['command']:
            raise RuntimeError('GUI could not prepare launch: ' + app.validation_var.get())
        profiles = dict(command=report['command'], robot=profile, world=app._map_config())
        profile_bytes = (json.dumps(profiles, sort_keys=True, indent=2) + '\n').encode('utf-8')
        (args.output / 'launch-profile.json').write_bytes(profile_bytes)
        report['launch_profile_sha256'] = sha256(profile_bytes).hexdigest()
        app._start_launch()
        until(page.ready, 300, 'arm page ready')
        report['model_sha256'] = page.state.get('model_sha256')
        pump(3.)
        screenshot(args.output / 'ready.png')
        pump(1.)
        names = page.joint_names
        if args.pick_place:
            pick_place(app, page, args, report, press, settle, until, pump, screenshot)
        elif args.bench_joint:
            bench_joints(page, report, args.bench_joint, press, settle, until, pump)
        elif args.flange_offset:
            until(lambda: page.measured_tool() is not None, 30, 'measured source flange')
            page.use_tool_pose()
            start = page.measured_tool()['position']
            target = [round(value + delta, 6) for value, delta in zip(start, args.flange_offset)]
            for variable, value in zip(page.tool_xyz, target):
                variable.set(value)
            page.tool_orientation.set('Position only')
            outcome = report['flange'] = dict(start_m=start, target_m=target, before_joints=measured())
            press(page.plan_pose_button)
            until(lambda: page.plan_matches() or page.planning().get('phase') == 'failed', 20, 'flange plan')
            outcome['plan'] = page.planning()
            if not page.plan_matches():
                raise RuntimeError(outcome['plan'].get('message'))
            press(page.execute_button)
            until(lambda: page.planning().get('phase') in {'succeeded', 'failed'}, 95, 'flange execution')
            outcome['execution'] = page.planning()
            outcome['measured_m'] = page.measured_tool()['position']
            outcome['after_joints'] = measured()
            outcome['motion_m'] = math.dist(start, outcome['measured_m'])
            outcome['error_m'] = math.dist(target, outcome['measured_m'])
            report['passed'] = bool(report['page_selected'] and outcome['execution']['phase'] == 'succeeded'
                                    and outcome['error_m'] <= .006
                                    and outcome['motion_m'] >= .5 * math.dist(start, target) > 0.)
            screenshot(args.output / 'flange.png')
        elif args.gripper_presets:
            config = page.arm()
            leader, = config['grip_presets']
            followers = [name for name, spec in config.get('couplings', {}).items() if spec['joint'] == leader]
            results = {}
            for label, button in zip(('open', 'close'), page.grip_buttons, strict=True):
                target = float(config['grip_presets'][leader][label])
                press(button)
                settle({leader: target, **{name: target for name in followers}}, 'gripper '+label)
                pump(1.)
                feedback = measured()
                results[label] = dict(target=target, leader=feedback[leader],
                    followers={name: feedback[name] for name in followers},
                    max_skew_rad=max((abs(feedback[name]-feedback[leader]) for name in followers), default=0.))
                screenshot(args.output/(label+'.png'))
                pump(.6)
            if set(results) != {'open', 'close'}:
                raise RuntimeError('Expected the two declared gripper presets')
            report['gripper'] = results
            report['passed'] = bool(report['page_selected'] and all(
                abs(row['leader']-row['target']) <= .03 and row['max_skew_rad'] <= .01 for row in results.values()))
            if leader in page.grip_openings:
                from robot_lab_utils.urdf_articulation import grip_aperture_interpolate
                opening, feedback, aperture, button = page.grip_openings[leader]
                requested_mm = round(aperture[-1][1]*500.)
                opening.set(requested_mm)
                target = grip_aperture_interpolate(requested_mm/1000., aperture, by_gap=True)
                press(button)
                settle({leader: target}, 'calibrated opening')
                pump(1.)
                inferred = grip_aperture_interpolate(measured()[leader], aperture)*1000.
                report['calibrated_opening'] = dict(command_mm=requested_mm, estimated_mm=inferred,
                    feedback=feedback.get(), shaft_target_rad=target, measured_shaft_rad=measured()[leader])
                report['passed'] = report['passed'] and abs(inferred-requested_mm) <= 1.
                screenshot(args.output/'opening.png')
        else:
            if page.rate_names:
                raise ValueError('Use --bench-joint for a fixed arm with continuous rolls')
            home = {n: round(v, 4) for n, v in measured().items()}
            report['home_measured'] = home
            # Targets inside each joint's declared range: a prismatic lift or a
            # 0.13 m telescope (the Stretch) cannot take the revolute arm's values.
            arm = profile['articulation']
            ranges = {n: (float(arm['joints'][n]['lower']), float(arm['joints'][n]['upper'])) for n in names[:2]}
            declared_home = {n: float(arm.get('home', {}).get(n, 0.)) for n in names}
            low, high = ranges[names[0]]
            apply_target = .5 if low <= .5 <= high else round((low + high)/2, 4)
            page.target_vars[names[0]].set(apply_target)
            press(page.apply_buttons[names[0]])
            settle({names[0]: apply_target}, 'apply J1 %g' % apply_target)
            # The page accepts jog steps up to 10% of the range.
            step = min(.2, round(.1*(ranges[names[1]][1] - ranges[names[1]][0]), 4))
            page.step.set(step)
            page.target_vars[names[1]].set(round(measured()[names[1]], 4))
            press(page.jog_buttons[names[1], 1])
            # A small jog (13 mm on the telescope) must be told from no motion.
            settle({names[1]: home[names[1]] + step}, 'jog J2 +%g' % step, tolerance=min(.03, step/3))
            screenshot(args.output / 'moved.png')
            pump(1.)                               # heartbeat resumes before the next command
            press(page.home_button)
            settle(declared_home, 'home')
            # Stop part-way through a long J1 move: the measured joint must hold.
            far = 2. if low <= 2. <= high else (high if high - declared_home[names[0]] >= declared_home[names[0]] - low else low)
            page.target_vars[names[0]].set(far)
            press(page.apply_buttons[names[0]])
            pump(.8)
            press(page.stop_button)
            pump(.5)
            until(page.ready, 10, 'feedback after stop')
            held = measured()[names[0]]
            pump(2.)
            drift = abs(measured()[names[0]] - held)
            stop_ok = drift < .02 and abs(held - far) > min(.3, .25*(high - low))
            report['stop'] = dict(held_at=round(held, 4), target_was=far, drift_after_rad=round(drift, 4), passed=stop_ok)
            press(page.home_button)
            settle(declared_home, 'home after stop', 40.)
            report['passed'] = bool(report['page_selected'] and len(report['rows']) == len(names) and stop_ok)
    except BaseException as exc:
        report['passed'] = False
        report['error'] = repr(exc)
        report['page_state'] = dict(status=page.status.get(), feedback=page.feedback.get(), owned=page.owned(),
                                    visible=page.visible(), selected=page.selected())
        if args.pick_place:
            report['pick_state'] = page.pick_state
        try:
            screenshot(args.output / 'failure.png')
        except Exception:
            pass
    finally:
        if app.process and app.process.poll() is None:
            app._stop_launch()
            try:
                until(lambda: not app._launch_running, 90, 'shutdown', require_launch=False)
            except TimeoutError:
                pass
        report['launch_returncode'] = app.process.poll() if app.process else None
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        (args.output / 'gui-output.log').write_text(app.output.get('1.0', 'end'))
        app._on_close()
    print(json.dumps({k: report.get(k) for k in ('passed', 'page_selected', 'rows', 'stop', 'error')}, indent=1))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
