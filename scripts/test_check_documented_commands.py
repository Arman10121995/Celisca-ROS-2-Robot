"""The documented-command checker on a small synthetic source tree."""
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_documented_commands import block_commands, revision, run, shell_blocks, split_commands, unwrap  # noqa: E402

PACKAGE_XML = '<package><name>%s</name></package>\n'


def tree(root):
    bringup = root/'src'/'demo_bringup'
    (bringup/'launch').mkdir(parents=True)
    (bringup/'package.xml').write_text(PACKAGE_XML % 'demo_bringup')
    (bringup/'launch'/'robot.launch.py').write_text(
        "DeclareLaunchArgument('robot_model')\nIncludeLaunchDescription('sim.launch.py')\n")
    (bringup/'launch'/'sim.launch.py').write_text("LaunchConfiguration('simulator')\n")
    tools = root/'src'/'demo_tools'
    (tools/'demo_tools').mkdir(parents=True)
    (tools/'package.xml').write_text(PACKAGE_XML % 'demo_tools')
    (tools/'setup.py').write_text("entry_points={'console_scripts': ['probe = demo_tools.probe:main', "
                                  "'demo-cli = demo_tools.probe:main']}\n")
    (tools/'demo_tools'/'probe.py').write_text(
        "for key in ('relief_m',):\n    parser.add_argument('--' + key.replace('_', '-'))\n"
        "parser.add_argument('--rate')\n")
    (root/'scripts').mkdir()
    (root/'scripts'/'shared.py').write_text("parser.add_argument('--download')\n")
    (root/'scripts'/'fetch.py').write_text("from shared import main\n")
    (root/'scripts'/'env.sh').write_text('export X=1\n')


DOC = '''# Demo

```bash
source scripts/env.sh && ros2 launch demo_bringup robot.launch.py robot_model:=a \\
    simulator:=mujoco
ros2 launch demo_bringup robot.launch.py robt_model:=a   # typo
ros2 launch demo_bringup absent.launch.py
ros2 run demo_tools probe --rate 2 --relief-m 3 --ros-args -p x:=1
ros2 run demo_tools prob
demo-cli --rate 1 --colour red
timeout 60 xvfb-run -a python3 scripts/fetch.py --download
GOALS=3 python3 scripts/missing.py
python3 -m demo_tools.probe --rate 1
colcon build --packages-select demo_tools demo_gone
ros2 topic echo /scan
RUN=$(mktemp -d "$ROOT/x-XXXX")
cat <<EOF > notes.txt
ros2 run not_a_command here
EOF
```

```python
ros2 launch demo_bringup absent.launch.py
```
'''


def test_commands_are_checked_against_the_source(tmp_path):
    tree(tmp_path)
    (tmp_path/'docs'/'tutorials').mkdir(parents=True)
    (tmp_path/'docs'/'tutorials'/'demo.md').write_text(DOC)
    report = run(tmp_path)
    failed = {(record['line'], problem) for record in report['commands'] if record['status'] == 'failed'
              for problem in record['problems']}
    assert failed == {
        (6, 'argument robt_model is not used by robot.launch.py or its includes'),
        (7, 'package demo_bringup has no launch file absent.launch.py'),
        (9, 'package demo_tools installs no executable prob'),
        (10, 'flag --colour not in src/demo_tools/demo_tools/probe.py'),
        (12, 'no file scripts/missing.py'),
        (14, 'no package demo_gone'),
    }
    ok = sorted(record['line'] for record in report['commands'] if record['status'] == 'ok')
    assert ok == [4, 4, 8, 11, 13]
    unchecked = {record['line']: record['kind'] for record in report['commands'] if record['status'] == 'unchecked'}
    assert unchecked == {15: 'ros2 topic', 16: 'substitution', 17: 'cat'}
    assert report['summary'] == dict(failed=6, ok=5, unchecked=3) and report['documents'] == 1


def test_parsing_helpers():
    assert [line for line, _ in block_commands(10, 'a \\\n  b\n# c\n$ d\n')] == [10, 13]
    assert list(shell_blocks('```python\nx\n```\n```bash\ny\n```\n')) == [(5, 'y\n')]
    assert split_commands('a x > out.log 2>&1 && b | c; d &') == [['a', 'x'], ['b'], ['c'], ['d']]
    assert split_commands("echo 'unterminated") is None
    assert unwrap(['A=1', 'timeout', '--signal=INT', '600', 'xvfb-run', '-a', 'python3', 'x.py']) == ['python3', 'x.py']


def test_revision_names_modified_documents_in_full(tmp_path):
    def git(*arguments):
        subprocess.run(['git', '-c', 'user.name=test', '-c', 'user.email=test@example.com', *arguments],
                       cwd=tmp_path, check=True, capture_output=True)
    (tmp_path/'docs').mkdir()
    for name in ('A.md', 'B.md'):
        (tmp_path/'docs'/name).write_text('old\n')
    git('init')
    git('add', '.')
    git('commit', '-m', 'docs')
    for name in ('A.md', 'B.md'):
        (tmp_path/'docs'/name).write_text('new\n')
    assert revision(tmp_path)['modified_documents'] == ['docs/A.md', 'docs/B.md']
