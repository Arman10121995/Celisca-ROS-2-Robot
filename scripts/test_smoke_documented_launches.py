"""The launch smoke runner: which commands it runs, and how it finds what they leave behind."""
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import smoke_documented_launches as smoke  # noqa: E402

LAUNCH = "DeclareLaunchArgument('gui', default_value='true')\nDeclareLaunchArgument(\n    'mode')\n"


def tree(root, text):
    package = root / 'src' / 'demo'
    (package / 'launch').mkdir(parents=True)
    (package / 'package.xml').write_text('<package><name>demo</name></package>')
    (package / 'launch' / 'sim.launch.py').write_text(LAUNCH)
    (root / 'README.md').write_text('```bash\n%s\n```\n' % text)
    (root / 'docs').mkdir()
    return root


def test_switches_only_the_windows_that_exist():
    assert smoke.headless(['ros2', 'launch', 'demo', 'x', 'gui:=true', 'mode:=nav'], {'gui', 'mode'}) == [
        'ros2', 'launch', 'demo', 'x', 'mode:=nav', 'gui:=false']


def test_repeated_commands_run_once_and_placeholders_are_marked(tmp_path):
    command = 'ros2 launch demo sim.launch.py mode:=nav'
    records = smoke.launches(tree(tmp_path, '\n'.join([command, command, 'ros2 launch demo sim.launch.py mode:=$RUN/x',
                                                       'ros2 topic list'])))
    assert [(len(r['documents']), r['nav'], r['placeholder']) for r in records] == [(2, True, False), (1, False, True)]
    assert records[0]['run'] == ['ros2', 'launch', 'demo', 'sim.launch.py', 'mode:=nav', 'gui:=false']


def test_a_replacement_makes_a_placeholder_runnable(tmp_path):
    record, = smoke.launches(tree(tmp_path, 'ros2 launch demo sim.launch.py mode:=$RUN/x'), [('$RUN', '/data')])
    assert not record['placeholder'] and record['run'][4] == 'mode:=/data/x'


def test_flight_launches_wait_for_every_vehicle(tmp_path):
    assert smoke.flight_topics(tmp_path, ['ros2', 'launch', 'x', 'y.launch.py'], ['mode:=nav']) == []
    root = Path(__file__).resolve().parents[1]
    assert smoke.flight_topics(root, ['ros2', 'launch', 'x', 'aerial_swarm.launch.py'], []) == [
        '/swarm/air1/px4/odometry', '/swarm/air2/px4/odometry']


def test_finds_a_process_that_left_its_group():
    child = subprocess.Popen(['sleep', '30'], start_new_session=True, env={**os.environ, smoke.MARK: 'test-mark'})
    try:
        assert list(smoke.marked('test-mark')) == [child.pid]
    finally:
        child.kill()
        child.wait()


def test_reads_a_dead_process_from_the_launch_log():
    line = '[ERROR] [spawner-4]: process has died [pid 12, exit code 1, cmd \'x\'].'
    assert smoke.DIED.findall(line) == [('spawner-4', '1')]
