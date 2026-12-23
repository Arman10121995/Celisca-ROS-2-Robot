#!/usr/bin/env python3
"""Run the block transport of a hand on an arm from the real Robot Lab window (R5.8).

Selects the robot, its transport map and Display, presses Run, waits for the arm page's measured state and presses
**Run transport**. Passes when the panel reports the judged cycle as passed. With ``--stop-at <stage>`` it presses
**Stop transport** at that stage instead and passes when the cycle has ended and the measured arm then stays still.

Requires DISPLAY or xvfb-run, a sourced workspace and one simulation at a time. ``--output`` must not exist yet.

  xvfb-run -a -s "-screen 0 1600x1000x24" python3 scripts/qualify_hand_transport_gui.py \\
      --robot asset_allegro_fer --simulator pybullet --output /workspace/molar/robot_lab_runtime/hands/transport-gui
"""
import argparse
import json
import time
from pathlib import Path

from robot_lab_gui.hand_transport_controls import CASES, SIMULATORS
from robot_lab_gui.launcher import SimulationLauncherGui

STILL_RAD = .02     # largest joint change over the watched seconds after a Stop


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--robot', required=True, choices=sorted(CASES))
    parser.add_argument('--simulator', required=True, choices=SIMULATORS)
    parser.add_argument('--stop-at', default='', help='stage at which to press Stop transport, for example "carry"')
    parser.add_argument('--timeout', type=float, default=900.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(robot=args.robot, simulator=args.simulator, map=CASES[args.robot][1], stop_at=args.stop_at, steps=[],
                  passed=False)
    app = SimulationLauncherGui()
    page = app.urdf_arm_controls
    panel = page.hand_transport
    started = time.monotonic()

    def step(**values):
        report['steps'].append(dict(values, wall_s=round(time.monotonic() - started, 2)))

    def until(predicate, seconds, label):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            app.update()
            if predicate():
                step(reached=label)
                return
            time.sleep(.02)
        raise TimeoutError(label)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            app.update()
            time.sleep(.02)

    def measured():
        return {name: channel['measured'] for name, channel in page.channels().items()}

    try:
        app.robot_var.set(args.robot)
        app.simulator_var.set(args.simulator)
        app.mode_var.set('display')
        app.map_var.set(CASES[args.robot][1])
        app.gui_var.set('false')
        app._update_from_selection()
        app.show_tab('Mobile arm')
        app.update()
        report['command'] = app.command_var.get()
        app._start_launch()
        until(lambda: page.ready() and panel.run_button.instate(['!disabled']), 300, 'Run transport enabled')
        pump(3.)
        panel.run_button.invoke()
        until(panel.running, 5, 'cycle started')
        report['cycle_directory'] = str(panel.out)
        if args.stop_at:
            until(lambda: panel.stage().startswith(args.stop_at) or not panel.running(), args.timeout, args.stop_at)
            if not panel.running():
                raise RuntimeError('the cycle ended before the stage: ' + panel.status.get())
            process = panel.process
            panel.stop_button.invoke()
            step(pressed='Stop transport', stage=panel.stage())
            pump(2.)
            before = measured()
            pump(3.)
            after = measured()
            report['joint_change_rad'] = max(abs(after[name] - before[name]) for name in before)
            report['cycle_ended'] = process.poll() is not None and not panel.running()
            report['passed'] = bool(page.ready() and report['cycle_ended'] and report['joint_change_rad'] <= STILL_RAD)
        else:
            stages = []

            def finished():
                if panel.running() and panel.stage() not in stages[-1:]:
                    stages.append(panel.stage())
                return not panel.running()

            until(finished, args.timeout, 'cycle finished')
            report['stages'] = stages
            report['passed'] = panel.status.get().startswith('Passed')
            # One cycle for each launch: the block now stands on the other support.
            report['second_run_blocked'] = bool(panel.run_button.instate(['disabled']) and panel.blocker())
            report['passed'] = report['passed'] and report['second_run_blocked']
        report['status'] = panel.status.get()
    except BaseException as exc:
        report['error'] = repr(exc)
        report['status'] = panel.status.get()
        report['page_status'] = page.status.get()
    finally:
        if app.process and app.process.poll() is None:
            app._stop_launch()
            try:
                until(lambda: not app._launch_running, 90, 'shutdown')
            except TimeoutError:
                pass
        report['launch_returncode'] = app.process.poll() if app.process else None
        (args.output / 'report.json').write_text(json.dumps(report, indent=1, default=str) + '\n')
        (args.output / 'gui-output.log').write_text(app.output.get('1.0', 'end'))
        app._on_close()
    print(json.dumps({k: report.get(k) for k in ('passed', 'status', 'error')}, indent=1, default=str))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
