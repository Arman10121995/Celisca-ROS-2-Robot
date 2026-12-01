"""V11: the coordinator applies its job seed to plants that have a seed contract."""
import pytest

from robot_lab_benchmark.concurrent_runner import apply_simulator_seed

LAUNCH = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py', 'robot_model:=bumperbot']


def test_gazebo_gets_the_job_seed():
    command, record = apply_simulator_seed(LAUNCH + ['simulator:=gazebo'], 42)
    assert command[-1] == 'sim_seed:=42'
    assert record == dict(applied=True, simulator='gazebo', argument='sim_seed', value=42)
    # Gazebo is the launch default.
    assert apply_simulator_seed(LAUNCH, 7)[0][-1] == 'sim_seed:=7'


def test_matching_seed_is_kept_and_a_conflict_refused():
    command, record = apply_simulator_seed(LAUNCH + ['sim_seed:=5'], 5)
    assert command.count('sim_seed:=5') == 1 and record['applied']
    with pytest.raises(ValueError, match='conflicts'):
        apply_simulator_seed(LAUNCH + ['sim_seed:=5'], 6)


@pytest.mark.parametrize('simulator', ['mujoco', 'pybullet', 'isaac'])
def test_exact_sensor_backends_record_why_no_seed_applies(simulator):
    command, record = apply_simulator_seed(LAUNCH + ['simulator:=' + simulator], 42)
    assert not any(part.startswith('sim_seed:=') for part in command)
    assert record['applied'] is False and record['simulator'] == simulator


def test_other_launches_are_unchanged():
    command = ['ros2', 'launch', 'robot_lab_bringup', 'shared_world.launch.py']
    assert apply_simulator_seed(command, 1) == (command, dict(applied=False, reason='launch has no simulator seed contract'))
