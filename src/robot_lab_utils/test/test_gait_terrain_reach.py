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


@pytest.mark.parametrize('robot', ['lab_octopod', 'lab_centipede'])
def test_stationary_support_requires_actual_load_and_holds_the_spine(robot):
    from robot_lab_utils.gait_terrain import TerrainStance
    folder = ROBOTS/robot
    model = GaitModel(load_description(folder/'urdf'/(robot+'.urdf')), folder/'config/gait.yaml')
    names = [leg['id'] for leg in model.legs]
    stance = TerrainStance(names, model.config['terrain_relief_m'], 0.)
    forces = dict.fromkeys(names + ['body'], 0.)
    forces.update(dict.fromkeys(names[:3], 2.))
    feet = {name: dict(height_offset_m=0., ahead_offset_m=0., spread_m=0.) for name in names}
    targets = model.initial.copy()
    transient = dict(forces, **{names[2]: 0.})
    frozen, done = stance.step(model, targets, dict(clock_time=.005, feet=feet), transient, .005)
    assert not done and np.array_equal(frozen, targets)
    for i in range(1, 21):
        now = i * .02
        previous = targets.copy()
        targets, done = stance.step(model, targets, dict(clock_time=now, feet=feet), forces, now)
        assert not done
        assert np.all(np.abs(targets - previous) <= model.velocity * .02 + 1e-10)
    moving = np.zeros(len(targets), dtype=bool)
    for name in names[3:]:
        idx = model.indices[name]
        moving[idx] = True
        assert model.position(name, targets[idx])[2] < model.home[name][2] - .001
    assert np.array_equal(targets[~moving], model.initial[~moving])
    forces.update(dict.fromkeys(names, 2.))
    for now in (.45, .55, .66):
        held, done = stance.step(model, targets, dict(clock_time=now, feet=feet), forces, now)
        assert np.array_equal(held, targets)
        assert done == (now == .66)
    held, done = stance.step(model, targets, dict(clock_time=.68, feet=feet), transient, .68)
    assert not done and np.array_equal(held, targets)
    with pytest.raises(ValueError, match='Fewer than three'):
        stance.step(model, targets, dict(clock_time=.77, feet=feet), transient, .77)
    with pytest.raises(ValueError, match='Fresh'):
        stance.step(model, targets, dict(clock_time=.5, feet=feet), forces, 1.)
    with pytest.raises(ValueError, match='timeout'):
        stance.step(model, targets, dict(clock_time=7., feet=feet), forces, 7.)


def test_segmented_stance_trim_respects_swing_support_and_reach():
    from robot_lab_utils.gait_terrain import balance_stance
    forces = dict(a=0., b=9., c=1., d=2., e=0., body=0.)
    mask = dict(a=True, b=True, c=True, d=True, e=False)
    trim = {'e': -.001}
    for _ in range(50):
        terrain = {n: {'offset': .029 if n == 'b' else 0.} for n in mask}
        balance_stance(terrain, trim, mask, forces, .02, .03)
    assert trim['a'] == -.004
    assert terrain['b']['offset'] == pytest.approx(.03)
    assert trim['e'] == 0.
    frozen = trim.copy()
    forces['c'] = 0.
    balance_stance({n: {'offset': 0.} for n in mask}, trim, mask, forces, .02, .03)
    assert trim == frozen


def test_centipede_resolves_one_seating_increment_without_moving_loaded_feet():
    from robot_lab_utils.gait_terrain import TerrainStance
    folder = ROBOTS / 'lab_centipede'
    model = GaitModel(load_description(folder/'urdf/lab_centipede.urdf'), folder/'config/gait.yaml')
    names = [leg['id'] for leg in model.legs]
    stance = TerrainStance(names, model.config['terrain_relief_m'], 0.)
    forces = dict.fromkeys(names + ['body'], 0.)
    forces.update(dict.fromkeys(names[:4], 20.))
    feet = {name: dict(height_offset_m=0., ahead_offset_m=0., spread_m=0.) for name in names}
    targets, seated = stance.step(model, model.initial.copy(), dict(clock_time=.02, feet=feet), forces, .02)
    assert not seated
    for name in names:
        indices = model.indices[name]
        if forces[name]:
            assert np.array_equal(targets[indices], model.initial[indices])
        else:
            dz = model.home[name][2] - model.position(name, targets[indices])[2]
            assert dz == pytest.approx(.0001, abs=.00002)


def test_centipede_blends_seated_feet_and_spine_only_at_entry():
    folder = ROBOTS / 'lab_centipede'
    model = GaitModel(load_description(folder/'urdf/lab_centipede.urdf'), folder/'config/gait.yaml')
    seated = model.initial.copy()
    seated[model.indices['leg_l1'].start + 1] += .01
    terrain = {n: dict(offset=-.001, swing_extra=.002) for n in model.home}
    args = (.11, [.02, 0., .02], seated, 'wave')
    normal, _, stance = model.targets(*args, terrain=terrain)
    first, error, _ = model.targets(*args, terrain=terrain, start_from=seated, start_fraction=0.)
    assert np.allclose(first, seated) and error <= .00015
    middle, error, _ = model.targets(*args, terrain=terrain, start_from=seated, start_fraction=.5)
    assert error <= .003
    for spine in model.config['spines']:
        i = model.names.index(spine['joint'])
        assert middle[i] == pytest.approx((seated[i]+normal[i])/2)
    last, error, planned = model.targets(*args, terrain=terrain, start_from=seated, start_fraction=1.)
    assert np.allclose(last, normal) and planned == stance and error <= .003
    with pytest.raises(ValueError):
        model.targets(*args, start_from=seated, start_fraction=float('nan'))
