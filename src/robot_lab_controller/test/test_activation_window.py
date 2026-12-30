"""Dense worlds need enough physics updates for ros2_control activation."""
from pathlib import Path
import runpy


def test_controller_launch_allows_slow_activation():
    launch = runpy.run_path(str(Path(__file__).parents[1] / 'launch/controller.launch.py'))
    options = launch['SPAWNER_OPTIONS']
    switch = float(options[options.index('--switch-timeout') + 1])
    response = float(options[options.index('--service-call-timeout') + 1])
    assert 5 < switch < response
    assert launch['generate_launch_description']().entities
