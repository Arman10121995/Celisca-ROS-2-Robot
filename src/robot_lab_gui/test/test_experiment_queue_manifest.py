"""The Concurrent experiments queue saves and loads the robot-lab-concurrent manifest."""
import json
import os
from types import SimpleNamespace

import pytest

pytestmark = [pytest.mark.integration, pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='Real Tk needs Xvfb')]

NAV = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=bumperbot',
       'map_name:=nav_maze', 'simulator:=gazebo', 'mode:=nav']


def test_queue_round_trips_cli_manifests_and_replays_runs(tmp_path):
    import tkinter as tk
    from robot_lab_benchmark.concurrent_runner import RunSpec
    from robot_lab_benchmark.replay_manifest import SCHEMA, load_specifications, write_manifest
    from robot_lab_gui.experiment_queue import ExperimentQueue

    root = tk.Tk()
    root.withdraw()
    try:
        output = tk.StringVar(master=root, value=str(tmp_path))
        queue = ExperimentQueue(root, SimpleNamespace(log=lambda text: None), output)
        queue.save_manifest(tmp_path/'empty.json')
        assert 'Queue jobs' in queue.status.get() and not (tmp_path/'empty.json').exists()

        cli = tmp_path/'cli.json'
        workload = dict(schema='robot_lab.nav2_workload.v1', goals=[[1.0, 2.0, 0.0]], truth_coordinates='selected_world')
        write_manifest(cli, [RunSpec(command=NAV, duration_s=600., seed=9, workload=workload)], 'cli', dict(base_revision='x'))
        queue.load_manifest(cli)
        assert len(queue.specifications) == 1 and 'Loaded 1 exact jobs' in queue.status.get()
        (row,) = queue.tree.get_children()
        assert queue.tree.item(row)['values'] == ['bumperbot', 'nav_maze', 'gazebo', 'workload', 'queued (manifest)']

        run = tmp_path/'job'/'run.json'
        run.parent.mkdir()
        run.write_text(json.dumps(dict(command=NAV + ['sim_seed:=9'], selection=dict(robot='bumperbot', map='nav_maze',
            backend='gazebo', workload='Nav2 point goals'), seed_requested=9, workload=workload, task_command=[],
            readiness_topic='/clock', requested_budgets=dict(duration_s=600., startup_timeout_s=300., max_rss_mb=4096.,
            max_cpu_percent=800., max_artifact_mb=64.))))
        queue.load_manifest(run)
        assert queue.tree.item(queue.tree.get_children()[1])['values'][-1] == 'queued (replay)'

        saved = tmp_path/'gui.json'
        queue.save_manifest(saved)
        document = json.loads(saved.read_text())
        assert document['schema'] == SCHEMA and document['created_by'] == 'gui' and len(document['jobs']) == 2
        jobs = load_specifications(saved)
        assert [job.seed for job in jobs] == [9, 9] and jobs[1].command[-1] == 'sim_seed:=9'
        assert jobs[1].selection['replay_of'] == str(run)

        queue.load_manifest(tmp_path/'missing.json')
        assert 'No such file' in queue.status.get() and len(queue.specifications) == 2
    finally:
        root.destroy()


def test_gait_goals_can_ask_for_terrain_mode(tmp_path):
    import tkinter as tk
    from robot_lab_gui.experiment_queue import ExperimentQueue

    root = tk.Tk()
    root.withdraw()
    try:
        value = lambda text: tk.StringVar(master=root, value=text)
        app = SimpleNamespace(log=lambda text: None, robot_var=value('lab_octopod'), map_var=value('gait_low_relief_room'),
            simulator_var=value('mujoco'), mode_var=value('gait'), command_var=value(
                'ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=lab_octopod mode:=gait'))
        queue = ExperimentQueue(root, app, tk.StringVar(master=root, value=str(tmp_path)))
        queue.workload.set('Gait navigation')
        queue.goals.set('0 0 0')
        queue.add()
        queue.gait_terrain.set(True)
        queue.add()
        assert len(queue.specifications) == 2, queue.status.get()
        assert 'terrain' not in queue.specifications[0].workload
        assert queue.specifications[1].workload['terrain'] is True
    finally:
        root.destroy()
