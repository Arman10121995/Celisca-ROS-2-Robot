#!/usr/bin/env python3
"""Exercise the original Stretch's cylinder pickup, loaded Nav2 and named release in Tk."""
import argparse
import json
import time
import tkinter
from pathlib import Path

from action_msgs.msg import GoalStatus
from robot_lab_gui.launcher import SimulationLauncherGui


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.output.resolve().parent.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Place the output directory on the mounted SSD.')
    args.output.mkdir(exist_ok=False)
    robot = 'menagerie_hello_robot_stretch'
    world = 'mobile_manipulation_lab_cylinder'
    cylinder = 'environment_pickup_cylinder'
    started = time.monotonic()
    report = dict(robot=robot, map=world, simulator='mujoco', passed=False)
    app = SimulationLauncherGui()
    articulation = app.arm_tab.articulation
    panel = articulation.mobile_tasks
    carry_trace = []

    def task_finished():
        state = panel.state
        if not panel.task_id or state.get('task_id') != panel.task_id:
            return False
        observation = state.get('object_measurement', {})
        stamp = observation.get('stamp', 0.)
        if (state.get('state') in ('navigating', 'navigation_settle')
                and state.get('payload_confirmed') and observation
                and (not carry_trace or stamp > carry_trace[-1]['stamp'])):
            carry_trace.append(dict(observation, physical_pose=state['physical_pose'],
                                    footprint_consumers=state['costmap_footprint_consumers']))
        return not state.get('active')

    def wait(check, seconds, stage):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            app.update()
            if check():
                return
            if app.process and app.process.poll() is not None:
                raise RuntimeError('Launch exited during ' + stage)
            time.sleep(.04)
        raise TimeoutError(stage)

    def press(button, available, seconds, stage):
        wait(lambda: available() and not button.instate(('disabled',)), seconds, stage)
        button.invoke()

    try:
        app.robot_var.set(robot)
        app.simulator_var.set('mujoco')
        app.mode_var.set('display')
        app.map_var.set(world)
        app.gui_var.set('false')
        app.experimental_assets_var.set(True)
        app.native_mobile_var.set(True)
        app.native_task_var.set('nav')
        app._update_from_selection()
        app.show_tab('Arm')
        app.update()
        command = report['command'] = app.command_var.get()
        if any(arg not in command for arg in
               ('enable_native_mobile:=true', 'native_task:=nav', 'map_name:=' + world)):
            raise RuntimeError('The GUI did not resolve the native navigation command.')
        app._start_launch()
        wait(panel.ready, 75., 'native mobile task feedback')
        report.update({key: panel.state[key] for key in ('source_sha256', 'scene_id')})
        report['panel_selected'] = app.control_notebook.select() == str(app.arm_tab)
        heartbeat = time.monotonic() + 1.5
        wait(lambda: time.monotonic() >= heartbeat and panel.ready(), 10., 'operator heartbeat')

        for channel, target in (('head_pan', -1.576), ('head_tilt', -.923)):
            wait(articulation.ready, 10., 'measured head state')
            articulation.channel.set(channel)
            articulation.select_channel()
            for attempt in range(2):
                articulation.target.set(target)
                articulation.buttons[2].invoke()
                try:
                    wait(lambda: articulation.ready()
                         and abs(articulation.current()['target'] - target) < .001, 6., channel + ' accepted')
                except TimeoutError:
                    if attempt:
                        raise
                else:
                    break
            wait(lambda: articulation.ready() and abs(articulation.current()['measured'] - target) < .035,
                 35., channel + ' settled')

        panel.pose_source.set('RGB-D upright objects')
        wait(lambda: cylinder in panel.state.get('perception_sources', {}).get('rgbd_primitive_top', []),
             45., 'camera cylinder fit')
        for field, value in (('object', cylinder), ('left_body', 'rubber_tip_left'),
                             ('right_body', 'rubber_tip_right')):
            panel.object_fields[field].set(value)
        press(panel.pick_preset_button, panel.editable, 25., 'matching tested pinch offset')
        press(panel.buttons['object_pick'], panel.editable, 25., 'camera pickup recipe')
        if len(panel.steps) != 7:
            raise RuntimeError(panel.status.get())
        for variable, value in zip(panel.pose, (1.2, 0., 0.)):
            variable.set(value)
        press(panel.buttons['navigate'], panel.editable, 90., 'loaded navigation recipe')
        if len(panel.steps) != 8 or panel.steps[-1]['kind'] != 'navigate':
            raise RuntimeError(panel.status.get())
        panel.place_support.set('Delivery bench')
        for variable, value in zip(panel.support_offset, (-.065, .10)):
            variable.set(value)
        panel.align_support.set(True)
        press(panel.buttons['object_place'], panel.editable, 10., 'named delivery recipe')
        report['steps'] = panel.steps.copy()
        if len(panel.steps) != 14 or not any(step.get('support_geom') for step in panel.steps):
            raise RuntimeError(panel.status.get())

        press(panel.buttons['run'], panel.editable, 15., 'run task')
        wait(task_finished, 700., 'terminal measurement')
        result = panel.state
        journal = [json.loads(line) for line in Path(result['journal']).read_text().splitlines()]
        report['passed'] = (
            report['panel_selected'] and result['state'] == 'measured_steps_reached'
            and result['object_outcome'] == 'released' and result['step'] == 14
            and bool(carry_trace)
            and any(set(row.get('navigation_footprint', {}).get('receipts', {})) == {'local', 'global'}
                    for row in journal)
            and any(row.get('nav2_result') == GoalStatus.STATUS_SUCCEEDED for row in journal)
            and any(row.get('object_condition') == 'released'
                    and row.get('support_geometry') == 'environment_delivery_bench_collision'
                    for row in journal)
        )
    except (OSError, KeyError, RuntimeError, ValueError, tkinter.TclError) as error:
        report['error'] = repr(error)
    finally:
        report['result'] = dict(panel.state)
        if app.process and app.process.poll() is None:
            app._stop_launch()
            deadline = time.monotonic() + 80.
            while app._launch_running and time.monotonic() < deadline:
                app.update()
                time.sleep(.04)
        report['launch_returncode'] = app.process.poll() if app.process else None
        report['passed'] = report['passed'] and report['launch_returncode'] == 0
        report['wall_s'] = round(time.monotonic() - started, 3)
        (args.output / 'loaded-carry.json').write_text(json.dumps(carry_trace, indent=2) + '\n')
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        (args.output / 'gui-output.log').write_text(app.output.get('1.0', 'end'))
        app._on_close()
    print(report['result'].get('state'), report.get('error') or report['result'].get('reason'), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
