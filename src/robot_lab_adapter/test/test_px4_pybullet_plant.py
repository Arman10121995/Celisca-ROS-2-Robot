"""The PyBullet PX4 plant (V5, 2026-12-07): the MuJoCo plant's vehicle on Bullet physics."""
import numpy as np
import pytest

pytest.importorskip('pybullet')
from robot_lab_adapter.px4_mujoco_plant import MASS, REST_HEIGHT_M  # noqa: E402
from robot_lab_adapter.px4_pybullet_plant import FRICTION, PyBulletPlant  # noqa: E402


@pytest.fixture
def plant():
    plant = PyBulletPlant('', (0., 0., 0.))
    yield plant
    plant.p.disconnect(plant.client)  # an open client takes the module calls of later tests


def test_disarmed_vehicle_rests_on_its_gear_and_full_throttle_lifts_it(plant):
    for _ in range(500):
        plant.step()
    position, q = plant.pose()
    assert position[2] == pytest.approx(REST_HEIGHT_M, abs=.01)
    assert abs(q[0]) == pytest.approx(1., abs=1e-3)
    plant.armed, plant.command = True, np.ones(4)
    for _ in range(250):                       # 1 s
        plant.step()
    assert plant.pose()[0][2] > REST_HEIGHT_M + .5
    assert plant.velocity()[2] > 0.


def test_bullet_friction_matches_the_other_backends(plant):
    assert plant.p.getDynamicsInfo(plant.body, -1, physicsClientId=plant.client)[1] == pytest.approx(FRICTION)
    assert plant.p.getDynamicsInfo(plant.body, -1, physicsClientId=plant.client)[0] == pytest.approx(MASS)
