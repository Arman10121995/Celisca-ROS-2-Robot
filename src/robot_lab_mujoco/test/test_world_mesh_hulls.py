"""World mesh staging keeps loose-body collision hulls (MuJoCo bridge).

Static world meshes get ``maxhullvert="4"``: rigid flexes own their contact.
The same cap on a loose payload made its collision a tetrahedron; an arch
part tilted 11 degrees at rest on the table (2026-12-07).
"""
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip('mujoco')
pytest.importorskip('rclpy')
from robot_lab_mujoco.mujoco_spawner import _stage_world_meshes  # noqa: E402

_CUBE = '''v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1
f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8
'''


def test_only_static_scenery_meshes_are_capped(tmp_path):
    for name in ('scenery', 'payload'):
        (tmp_path / (name + '.obj')).write_text(_CUBE)
    staged = ET.fromstring(_stage_world_meshes(f'''<mujoco><asset>
      <mesh name="scenery" file="{tmp_path / 'scenery.obj'}"/>
      <mesh name="payload" file="{tmp_path / 'payload.obj'}" scale="0.05 0.05 0.05"/></asset>
      <worldbody><geom type="mesh" mesh="scenery"/>
        <body name="part" pos="0 0 2"><freejoint name="part_free"/><geom type="mesh" mesh="payload"/></body>
      </worldbody></mujoco>'''))
    hulls = {mesh.get('name'): mesh.get('maxhullvert') for mesh in staged.iter('mesh')}
    assert hulls['payload'] is None
    assert hulls['scenery'] == '4'
