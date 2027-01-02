import itertools
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_lab_adapter.aerial_swarm_model import (
    around_columns, clear_anchor, identities, slot_order, slots, velocities)


@pytest.mark.parametrize('count', [2, 3, 4])
def test_identities_2_to_4(count):
    members = identities(count)
    assert len(members) == count
    for item, index in zip(members, range(count)):
        assert item['id'] == 'air' + str(index + 1)
        assert item['instance'] == index
        assert item['system_id'] == index + 1
        assert item['port'] == 14580 + index
        assert item['entity'] == 'x500_' + str(index)
        assert item['namespace'] == '/swarm/air' + str(index + 1)


@pytest.mark.parametrize('bad', [1, 5, 0, 2.5, '2', None])
def test_identities_rejects_out_of_range(bad):
    with pytest.raises(ValueError, match='2–4'):
        identities(bad)


def test_identities_uses_fresh_dicts():
    members = identities(2)
    members[0]['port'] = 9999
    assert members[1]['port'] == 14581


@pytest.mark.parametrize('mode,positions,expected', [
    ('formation', {'a': [0., 0., 0.], 'b': [0., 6., 0.]},
     {'a': [0., 0.75, 0.], 'b': [0., -0.75, 0.]}),
    ('rendezvous', {'a': [10., 0., 0.], 'b': [-10., 0., 0.]},
     {'a': [-1., 0., 0.], 'b': [1., 0., 0.]}),
])
def test_velocities_formation_and_rendezvous(mode, positions, expected):
    result = velocities(mode, positions, spacing=3., maximum=1.)
    assert set(result) == set(expected)
    for name in result:
        assert len(result[name]) == 3
        assert result[name] == pytest.approx(expected[name], abs=1e-6)


def test_velocities_dispersion_opens_bounded():
    positions = {'a': [0., 0., 0.], 'b': [1., 0., 0.], 'c': [0., 1., 0.]}
    result = velocities('dispersion', positions, spacing=3., maximum=1.)
    for name, v in result.items():
        assert v != [0., 0., 0.]
        assert np.linalg.norm(v) <= 1.0 + 1e-6
    def dist(x, y):
        return float(np.linalg.norm(np.array(x) - np.array(y)))
    before = sum(dist(positions[x], positions[y])
                 for x, y in [('a', 'b'), ('a', 'c'), ('b', 'c')])
    after = sum(dist(result[x], result[y]) for x, y in [('a', 'b'), ('a', 'c'), ('b', 'c')])
    assert after > before


def test_velocities_flocking_include_forward_bias():
    positions = {'a': [0., 0., 0.], 'b': [1., 0., 0.]}
    result = velocities('flocking', positions, spacing=3., maximum=1.)
    assert 'a' in result and 'b' in result
    assert result['a'][0] > 0 or result['b'][0] > 0


def test_velocities_formation_holds_common_altitude():
    # The formation anchor height is shared by every member; z corrections
    # drive each member toward that common height independent of XY.
    positions = {'a': [0., -3., 0.9], 'b': [0., 0., 1.0], 'c': [0., 3., 1.1]}
    result = velocities('formation', positions, spacing=3., maximum=1.)
    assert result['a'] == pytest.approx([0., 0., 0.05], abs=1e-6)
    assert result['b'] == pytest.approx([0., 0., 0.], abs=1e-6)
    assert result['c'] == pytest.approx([0., 0., -0.05], abs=1e-6)


def test_velocities_formation_four_members_keep_altitude():
    positions = {
        'air1': [0., -4.5, 0.95], 'air2': [0., -1.5, 1.05],
        'air3': [0., 1.5, 1.0], 'air4': [0., 4.5, 0.9],
    }
    result = velocities('formation', positions, spacing=3., maximum=1.)
    for name, v in result.items():
        assert v[0] == pytest.approx(0., abs=1e-6) and v[1] == pytest.approx(0., abs=1e-6)
    assert result['air1'][2] == pytest.approx(0.0125, abs=1e-6)
    assert result['air2'][2] == pytest.approx(-0.0375, abs=1e-6)
    assert result['air3'][2] == pytest.approx(-0.0125, abs=1e-6)
    assert result['air4'][2] == pytest.approx(0.0375, abs=1e-6)


@pytest.mark.parametrize('mode', ['cooperative_coverage', 'merge', 'hold', 'hover'])
def test_velocities_rejects_unsupported_kernel(mode):
    with pytest.raises(ValueError):
        velocities(mode, {'a': [0., 0., 0.], 'b': [0., 3., 0.]})


@pytest.mark.parametrize('positions', [
    {'a': [0., 0., 0.], 'b': [float('nan'), 0., 0.]},
    {'a': [0., 0., 0.]},
    {'a': [0., 0., 0.], 'b': [0., 3., 0.], 'c': [0., 6., 0.], 'd': [0., 9., 0.], 'e': [0., 12., 0.]},
])
def test_velocities_rejects_invalid_positions(positions):
    with pytest.raises(ValueError):
        velocities('formation', positions, spacing=3.)


def _fly(start, order, anchor, columns=(), seconds=120.):
    """Kinematic flight with the controller's 2 m peer guard; returns slot error and closest pass."""
    positions = {name: np.array(p, dtype=float) for name, p in start.items()}
    closest = math.inf
    for _ in range(int(seconds/.1)):
        commands = velocities('formation', positions, 3., anchor, maximum=.2, order=order)
        steps = {}
        for name, command in commands.items():
            world = around_columns(positions[name], command, columns)
            target = positions[name]+np.clip(world*.5, -.25, .25)
            clear = (all(math.dist(target, p) >= 2. for other, p in positions.items() if other != name)
                     and all(math.hypot(*(target[:2]-np.array(c[:2]))) >= 2.5 for c in columns))
            steps[name] = world*.1 if clear else np.zeros(3)
        for name, step in steps.items():
            positions[name] = positions[name]+step
        closest = min([closest]+[math.dist(a, b) for a, b in itertools.combinations(positions.values(), 2)])
    targets = slots(anchor, order, 3.)
    return max(math.dist(positions[name], targets[name]) for name in targets), closest


@pytest.mark.parametrize('count', [2, 3, 4])
def test_formation_forms_from_the_automatic_spawn_grid(count):
    """Slots by name made 3 and 4 drones change places, and the peer guard held them for good."""
    start = {'air%d' % (i+1): [x*3., y*3., 1.5]
             for i, (x, y) in enumerate([(0, 0), (-1, 0), (0, -1), (0, 1)][:count])}
    error, closest = _fly(start, slot_order(start), np.mean(list(start.values()), axis=0))
    assert error < .05 and closest > 2.


@pytest.mark.parametrize('count,lost', [(n, i) for n in (3, 4) for i in range(n)])
def test_formation_settles_beside_a_lost_member(count, lost):
    names = ['air%d' % (i+1) for i in range(count)]
    start = slots([0., 0., 1.5], names, 3.)
    column = start.pop(names[lost]).tolist()
    order = slot_order(start)
    anchor = clear_anchor([0., 0., 1.5], order, 3., [column])
    error, closest = _fly(start, order, anchor, [column])
    assert error < .05 and closest > 2.


def test_clear_anchor_keeps_a_free_formation_and_reports_a_full_world():
    assert clear_anchor([0., 0., 2.], ['a', 'b'], 3., [[9., 0., 2.]]) == [0., 0., 2.]
    assert clear_anchor([0., 0., 2.], ['a', 'b'], 3., [], lambda targets: False) is None


def test_slot_order_is_the_least_total_squared_travel():
    rng = np.random.default_rng(3)
    for _ in range(50):
        points = {name: rng.uniform(-5, 5, 3) for name in 'abcd'}
        def cost(order):
            return sum(np.sum((points[n]-t)**2) for n, t in slots([1., 2., 0.], order, 3.).items())
        assert cost(slot_order(points)) == pytest.approx(min(map(cost, itertools.permutations('abcd'))))
