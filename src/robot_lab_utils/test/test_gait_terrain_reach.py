"""Every terrain the gait accepts must stay inside the 3 mm IK stop at full stride."""
import math
from pathlib import Path

import numpy as np
import pytest

from robot_lab_utils.gait_model import GaitModel
from robot_lab_utils.gait_terrain import TerrainAdaptation
from robot_lab_utils.robot_description import load_description

ROBOTS = Path(__file__).resolve().parents[2]/'robot_lab_robots'


@pytest.mark.parametrize('robot', ['hexapod_ros2', 'lab_octopod', 'lab_centipede'])
def test_accepted_relief_is_reachable_by_every_leg(robot):
    folder = ROBOTS/robot
    model = GaitModel(load_description(folder/'urdf'/(robot+'.urdf')), folder/'config/gait.yaml')
    config = model.config
    relief = config['terrain_relief_m']
    for leg in model.legs:
        for height in (config['step_height']+2*relief, -relief):
            for angle in np.linspace(0, 2*math.pi, 8, endpoint=False):
                offset = np.array([math.cos(angle)*config['max_stride']/2, math.sin(angle)*config['max_stride']/2, height])
                q = np.array(leg['initial'])
                for part in (.25, .5, .75, 1.):
                    q, error = model.solve(leg['id'], model.home[leg['id']]+part*offset, q)
                assert error <= .003, (leg['id'], height, angle)


def test_one_raised_foot_is_offset_by_no_more_than_the_relief_limit():
    names = ['a', 'b', 'c', 'd']
    adapter = TerrainAdaptation(names, .03)
    for step in range(60):
        stamp = 1.+.1*step
        feet = {name: dict(height_offset_m=.06*(name == 'd'), ahead_offset_m=.06*(name == 'd'), spread_m=0.) for name in names}
        result = adapter.step(dict(clock_time=stamp, feet=feet), stamp)
    assert result['d']['offset'] == pytest.approx(.03)
    assert result['a']['offset'] == pytest.approx(-.03)
