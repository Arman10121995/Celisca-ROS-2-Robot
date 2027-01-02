"""The camera's mirror world draws a textured model once (R7.2, 2026-12-26).

The tiny renderer draws the collision shape of a body without a visual, so a
"hidden" untextured copy speckled every calibration board.
"""
import os

import numpy as np
import pytest

p = pytest.importorskip('pybullet')
pytest.importorskip('rclpy')
from robot_lab_pybullet.pybullet_spawner import PyBulletSpawner, _render_rgbd  # noqa: E402
from robot_lab_utils import camera_model  # noqa: E402

_WORLD = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_maps', 'maps', 'calibration_room', 'worlds',
                      'calibration_room.world')
_BOARD = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_models', 'models',
                      'robot_lab_calibration_board', 'meshes', 'board.dae')


class _Log:
    def info(self, _message):
        pass
    warn = error = info


def _speckle(client):
    """Pixels far from the median of their 3 x 3 neighbourhood, over a turn on the spot."""
    count = 0
    for yaw in np.arange(12) * np.pi / 6:
        rgb, _ = _render_rgbd([0, 0, .3], [0, 0, np.sin(yaw / 2), np.cos(yaw / 2)], dict(camera_model.OAKD),
                              client=client)
        grey = rgb.astype(np.float32).mean(axis=2)
        around = np.stack([np.roll(grey, (dy, dx), (0, 1)) for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
        count += int((np.abs(np.median(around, axis=0) - grey) > 60).sum())
    return count


def test_boards_are_drawn_once_in_the_mirror_world():
    pytest.importorskip('ament_index_python')
    with open(_BOARD, 'rb') as mesh:
        if mesh.read(7) == b'version':
            pytest.skip('the board mesh is a Git LFS pointer in this checkout')
    physics, mirror = p.connect(p.DIRECT), p.connect(p.DIRECT)
    if physics != 0:
        pytest.skip('the physics client is not client 0 in this process')
    try:
        node = PyBulletSpawner.__new__(PyBulletSpawner)
        node.get_logger = lambda: _Log()
        node._free_bodies, node._mirror_free_bodies = {}, {}
        node._free_bodies_pub, node._actor_bodies = None, []
        node._load_sdf_world(_WORLD, client=mirror)
        boards = [body for body in (p.getBodyUniqueId(i, physicsClientId=mirror)
                                    for i in range(p.getNumBodies(physicsClientId=mirror)))
                  if p.getVisualShapeData(body, physicsClientId=mirror)[0][2] == p.GEOM_MESH]
        assert len(boards) == 14
        # The untextured copies gave ten times this.
        assert _speckle(mirror) < 6000
    finally:
        p.disconnect(mirror)
        p.disconnect(physics)
