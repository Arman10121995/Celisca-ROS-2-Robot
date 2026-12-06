"""Scripted world actors are mocap bodies that range sensors see (V2/V9 actor maps)."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("rclpy")

from robot_lab_mujoco.mujoco_spawner import MuJoCoSpawner, _add_actor_bodies  # noqa: E402
from robot_lab_utils.actor_motion import ActorTrack  # noqa: E402

SCENE = '<mujoco><worldbody><geom name="floor" type="plane" size="5 5 .1"/></worldbody></mujoco>'


def walker():
    return ActorTrack(dict(name='walker_0', shape='cylinder', size=[.25, 1.7], half_height=.85, delay_start=0.,
                           loop=True, origin=[0.] * 6, trajectories=[dict(tension=1., waypoints=[
                               (0., [-2, 0, 0, 0, 0, 0]), (4., [2, 0, 0, 0, 0, 0])])]))


@pytest.mark.parametrize('collide', [False, True])
def test_walker_moves_and_is_seen(collide):
    track = walker()
    model = mujoco.MjModel.from_xml_string(_add_actor_bodies(SCENE, [track], collide))
    data = mujoco.MjData(model)
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'actor__walker_0')
    geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'actor__walker_0__geom')
    assert model.body_mocapid[body] >= 0
    assert (model.geom_contype[geom], model.geom_conaffinity[geom]) == ((1, 1) if collide else (0, 0))
    node = SimpleNamespace(_actor_tracks=[track], _model=model, _data=data,
                           get_logger=lambda: SimpleNamespace(info=lambda *_: None))
    data.time = 2.
    MuJoCoSpawner._move_actors(node)
    mujoco.mj_forward(model, data)
    assert data.xpos[body] == pytest.approx((0., 0., .85))
    hit = np.array([-1], dtype=np.int32)
    distance = mujoco.mj_ray(model, data, np.array([0., -3., .3]), np.array([0., 1., 0.]), None, 1, -1, hit)
    assert hit[0] == geom and distance == pytest.approx(2.75, abs=1e-6)
    data.time = 4.
    MuJoCoSpawner._move_actors(node)
    assert data.mocap_pos[model.body_mocapid[body]] == pytest.approx((2., 0., .85))
    assert math.isclose(data.mocap_quat[model.body_mocapid[body]][0], 1.)
