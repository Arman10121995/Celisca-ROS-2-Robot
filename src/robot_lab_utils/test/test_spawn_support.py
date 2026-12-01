"""V5: the generic X500 spawn-support probe over primitive scenes."""
from types import SimpleNamespace

import numpy as np

from robot_lab_utils.aerial_takeoff import spawn_support


def box(position, size, model='floor'):
    return dict(type='box', position=np.array(position, float), size=list(size),
                rotation=np.eye(3), model=model)


def scene(*shapes):
    return SimpleNamespace(shapes=list(shapes))


def test_feet_on_the_floor_pass():
    result = spawn_support(scene(box([0, 0, -.05], [10, 10, .1])), 0, 0, .013)
    assert not result['embedded'] and not result['floating'] and not result['unsupported']
    assert result['max_gap_m'] == .013


def test_feet_under_a_raised_floor_are_embedded():
    """small_warehouse: GroundB tops out 34 mm above the spawn (2026-11-28)."""
    result = spawn_support(scene(box([0, 0, -.066], [10, 10, .2], 'GroundB')), 0, 0, .013)
    assert result['embedded']
    assert result['points'][0]['embedded'][0]['top_m'] == .034


def test_feet_high_above_support_float_and_missing_floor_is_unsupported():
    assert spawn_support(scene(box([0, 0, -.05], [10, 10, .1])), 0, 0, .3)['floating']
    assert spawn_support(scene(box([5, 5, -.05], [1, 1, .1])), 0, 0, .013)['unsupported']


def test_a_table_overhead_is_not_support_or_embedding():
    result = spawn_support(scene(box([0, 0, -.05], [10, 10, .1]), box([0, 0, .75], [1, 1, .05], 'table')), 0, 0, .013)
    assert not result['embedded'] and result['max_gap_m'] == .013


def test_a_spawn_under_a_heightfield_is_embedded():
    """terrain_heightfield: the spawn sat 1.45 m under the heightmap (V5, 2026-11-22)."""
    import trimesh
    sheet = trimesh.Trimesh(vertices=[[-5, -5, 0], [5, -5, 0], [5, 5, 0], [-5, 5, 0]], faces=[[0, 1, 2], [0, 2, 3]])
    terrain = dict(type='heightmap', position=np.array([0., 0., 1.45]), rotation=np.eye(3),
                   surface=sheet, model='terrain')
    result = spawn_support(scene(terrain, box([0, 0, -.05], [10, 10, .1])), 0, 0, .013)
    assert result['embedded'] and result['points'][0]['embedded'][0]['top_m'] == 1.45
