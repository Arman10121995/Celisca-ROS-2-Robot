"""Run the judged block transport of a hand on an arm (scripts/hand_transport_cycle.py) from the arm page.

The cycle is a child process that commands the same articulation interface as the page. The page owns it: a page
Stop, lost feedback, a changed selection or a closed page ends the process before the measured joints are held.
"""
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import ttk

SCRIPT = 'scripts/hand_transport_cycle.py'
# robot: (grasp module, transport map), the names of robot_lab_utils.hand_arm and robot_lab_maps.
CASES = {'asset_%s_%s' % (hand, arm): (module, '%s_%s_transport' % (hand, arm))
         for module, hand, arm in (('leap_bench', 'leap', 'fer'), ('allegro_transport', 'allegro', 'fer'),
                                   ('shadow_bench', 'shadow', 'ur10e'), ('robotiq_bench', 'robotiq', 'fer'),
                                   ('umi_bench', 'umi', 'fer'), ('dexee_bench', 'dexee', 'ur10e'))}
SIMULATORS = ('pybullet', 'isaac')
CHECKS = ('grasp', 'lift', 'hold', 'carry', 'placed', 'release', 'home')


def command(script, robot, simulator, description):
    return [sys.executable, str(script), CASES[robot][0], '--simulator', simulator, '--description', str(description)]


def last_stage(text):
    """The newest 'stage: <name>' line of the cycle's stderr, in words."""
    stages = [line[len('stage: '):] for line in text.splitlines() if line.startswith('stage: ')]
    return stages[-1].replace('_', ' ') if stages else 'starting'


def summary(report):
    """One status text for a finished cycle's JSON report."""
    checks = report.get('checks') or {}
    if report.get('passed') is True and checks and all(checks.get(name) is True for name in CHECKS):
        return 'Passed · block moved %.0f mm, set down %.1f mm from its target.' % (
            1000*report['transport_m'], 1000*report['place_error_m'])
    failed = [name for name in CHECKS if name in checks and not checks[name]]
    reason = report.get('error') or ('checks not met: ' + ', '.join(failed) if failed else 'incomplete report')
    return 'Not passed · %s.' % reason


class HandTransportControls(ttk.LabelFrame):
    """Shown for the hand-arm robots; runs one cycle for each simulation launch."""

    def __init__(self, parent, page):
        super().__init__(parent, text='Block transport', padding=4)
        self.page = page
        self.process = self.used_launch = self.out = None
        self.columnconfigure((0, 1), weight=1)
        self.run_button = ttk.Button(self, text='Run transport', command=self.run)
        self.run_button.grid(row=0, column=0, sticky='ew', padx=2)
        self.stop_button = ttk.Button(self, text='Stop transport', style='Danger.TButton',
                                      command=lambda: page.stop('Transport stopped; holding measured arm.'))
        self.stop_button.grid(row=0, column=1, sticky='ew', padx=2)
        self.status = tk.StringVar(value='')
        ttk.Label(self, textvariable=self.status, wraplength=290, justify='left').grid(
            row=1, column=0, columnspan=2, sticky='ew', pady=4)

    def case(self):
        return CASES.get(self.page.app.robot_var.get())

    def blocker(self):
        """Why a cycle cannot start now, or an empty text."""
        app = self.page.app
        _module, world = self.case()
        if app.simulator_var.get() not in SIMULATORS:
            return 'Choose PyBullet or Isaac; the transport is not set up on this simulator.'
        if app.map_var.get() != world:
            return 'Choose the map %s, which holds the block and its two supports.' % world
        if self.used_launch is not None and self.used_launch is app.process:
            return 'Restart the simulation to put the block back on its first support.'
        if not self.page.ready():
            return 'Run the simulation and wait for measured joint state.'
        return ''

    def running(self):
        return self.process is not None

    def run(self):
        if self.running() or self.case() is None or self.blocker():
            return False
        from .lab_tabs import WORKSPACE_ROOT
        from .launcher import subprocess_env
        app, env = self.page.app, subprocess_env()
        root = Path(env.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
        self.out = root/'hand_transport'/('%s-%s-%s' % (app.robot_var.get(), app.simulator_var.get(),
                                                      datetime.now().strftime('%Y%m%d-%H%M%S')))
        try:
            self.out.mkdir(parents=True)
            with open(self.out/'report.json', 'w') as report, open(self.out/'progress.log', 'w') as progress:
                self.process = subprocess.Popen(
                    command(WORKSPACE_ROOT/SCRIPT, app.robot_var.get(), app.simulator_var.get(),
                            app._resolve_robot_path()),
                    stdout=report, stderr=progress, env=env, cwd=str(WORKSPACE_ROOT), start_new_session=True)
        except OSError as exc:
            self.status.set('The transport did not start: %s' % exc)
            return False
        self.used_launch = app.process
        self.page.update_buttons()
        return True

    def stop(self):
        """End a running cycle at once, so that no target of it can follow the page's Stop."""
        if not self.running():
            return
        process, self.process = self.process, None
        process.kill()
        try:
            process.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            pass
        self.status.set('Stopped · %s\n%s' % (self.stage(), self.out))

    def stage(self):
        try:
            # The planner's mesh warnings share this file; the stages are its short lines.
            return last_stage((self.out/'progress.log').read_text(errors='replace'))
        except OSError:
            return 'starting'

    def _finish(self):
        self.process = None
        try:
            text = summary(json.loads((self.out/'report.json').read_text()))
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            text = 'The cycle ended without a report (last stage: %s).' % self.stage()
        self.status.set('%s\n%s' % (text, self.out))

    def refresh(self):
        """Poll the cycle and set the buttons (the page's tick calls this)."""
        if self.running():
            if self.process.poll() is None:
                self.status.set('Running · ' + self.stage())
            else:
                self._finish()
        if self.case() is None:
            self.grid_remove()
            return
        self.grid()
        blocker = '' if self.running() else self.blocker()
        self.run_button.state(['disabled'] if self.running() or blocker else ['!disabled'])
        self.stop_button.state(['!disabled'] if self.running() else ['disabled'])
        if self.running():
            return
        if self.used_launch is not None and self.used_launch is self.page.app.process:
            return    # keep the result of this launch's cycle in view
        self.status.set(blocker or 'The hand picks the block, carries it 0.3 m and sets it down; '
                                   'simulator truth judges each stage.')
