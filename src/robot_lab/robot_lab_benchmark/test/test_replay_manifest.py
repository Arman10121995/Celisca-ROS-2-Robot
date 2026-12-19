"""The shared GUI/CLI experiment manifest and run.json replay."""
import json

import pytest

from robot_lab_benchmark.concurrent_runner import RunSpec
from robot_lab_benchmark.replay_manifest import SCHEMA, build_manifest, load_specifications, write_manifest

NAV = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=bumperbot',
       'map_name:=nav_maze', 'simulator:=gazebo', 'mode:=nav', 'gui:=false']
GOALS = dict(schema='robot_lab.nav2_workload.v1', goals=[[1.0, 2.0, 0.5]], truth_coordinates='selected_world')
PROVENANCE = dict(base_revision='0123abc')


def nav_job(**overrides):
    return RunSpec(**dict(dict(command=list(NAV), duration_s=600., seed=7, workload=GOALS,
                               selection=dict(robot='bumperbot', map='nav_maze', backend='gazebo', mode='nav',
                                              workload='Nav2 point goals')), **overrides))


def test_manifest_round_trip_keeps_every_field(tmp_path):
    path = tmp_path/'queue.json'
    manifest = write_manifest(path, [nav_job(), RunSpec(command=list(NAV[:-2]), duration_s=30.)], 'gui', PROVENANCE)
    assert manifest['schema'] == SCHEMA and manifest['created_by'] == 'gui' and manifest['source'] == PROVENANCE
    loaded = load_specifications(path)
    assert [vars(job) for job in loaded] == [vars(job) for job in (nav_job(), RunSpec(command=list(NAV[:-2]), duration_s=30.))]
    assert loaded[0].workload['goals'] == [[1.0, 2.0, 0.5]] and loaded[0].seed == 7


def test_plain_runspec_list_still_loads(tmp_path):
    path = tmp_path/'list.json'
    path.write_text(json.dumps([dict(command=NAV, duration_s=45.)]))
    (job,) = load_specifications(path)
    assert job.command == NAV and job.duration_s == 45.


def test_invalid_and_unknown_jobs_are_refused(tmp_path):
    path = tmp_path/'bad.json'
    path.write_text(json.dumps(dict(schema=SCHEMA, jobs=[dict(command=NAV, colour='red')])))
    with pytest.raises(ValueError, match='unknown job fields colour'):
        load_specifications(path)
    path.write_text(json.dumps(dict(schema=SCHEMA, jobs=[dict(command=NAV, duration_s=7200.)])))
    with pytest.raises(ValueError, match='bounded'):
        load_specifications(path)
    with pytest.raises(ValueError, match='created_by'):
        build_manifest([nav_job()], 'someone', PROVENANCE)


def recorded_run(job, identifier, command=None):
    """What ConcurrentRunner.execute writes to run.json for a job."""
    return dict(id=identifier, state='task_process_completed', command=command or job.command,
                task_command=job.task_command, workload=job.workload or None, selection=job.selection,
                seed_requested=job.seed, readiness_topic=job.readiness_topic, readiness_stall_s=None,
                requested_budgets=dict(duration_s=job.duration_s, startup_timeout_s=job.startup_timeout_s,
                                       max_rss_mb=job.max_rss_mb, max_cpu_percent=job.max_cpu_percent,
                                       max_artifact_mb=job.max_log_mb))


def test_finished_runs_replay_their_recorded_job(tmp_path):
    seeded = NAV + ['sim_seed:=7']
    for identifier in ('a1', 'b2'):
        (tmp_path/identifier).mkdir()
        (tmp_path/identifier/'run.json').write_text(json.dumps(recorded_run(nav_job(), identifier, seeded)))
    replays = load_specifications(tmp_path)
    assert len(replays) == 2
    first = replays[0]
    assert first.command == seeded and first.seed == 7 and first.workload['goals'] == [[1.0, 2.0, 0.5]]
    assert first.duration_s == 600. and first.readiness_stall_s == 10.
    assert first.selection['replay_of'].endswith('a1/run.json') and first.selection['robot'] == 'bumperbot'
    (single,) = load_specifications(tmp_path/'b2')
    assert single.selection['replay_of'].endswith('b2/run.json')
    (tmp_path/'empty').mkdir()
    with pytest.raises(ValueError, match='holds no run.json'):
        load_specifications(tmp_path/'empty')


def test_changed_or_missing_session_presets_are_refused(tmp_path):
    preset = tmp_path/'fleet-1.yaml'
    preset.write_text('schema_version: 1\n')
    command = ['ros2', 'launch', 'robot_lab_bringup', 'shared_world.launch.py', 'session:='+str(preset),
               'map_name:=fleet_facility', 'navigation:=true']
    path = tmp_path/'fleet.json'
    manifest = write_manifest(path, [RunSpec(command=command)], 'cli', PROVENANCE)
    assert set(manifest['jobs'][0]['preset_sha256']) == {str(preset)}
    assert load_specifications(path)[0].command == command
    preset.write_text('schema_version: 2\n')
    with pytest.raises(ValueError, match='changed since'):
        load_specifications(path)
    preset.unlink()
    with pytest.raises(ValueError, match='is missing'):
        load_specifications(path)
