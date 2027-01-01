"""A foot on a slope stands still with the contacts the walking robots use."""
import math
from pathlib import Path
import sys

import pytest

mujoco = pytest.importorskip('mujoco')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.joint_pd import JointPDCommand  # noqa: E402
from robot_lab_mujoco.mujoco_spawner import _sticking_contacts  # noqa: E402

SLOPE = math.radians(20.)
LOAD = 40.  # N on a light foot: its share of the robot's weight
SCENE = f'''<mujoco><option timestep=".005" integrator="implicitfast"/><worldbody>
<geom name="floor" type="plane" size="5 5 .1" euler="0 {math.degrees(SLOPE)} 0"/>
<body name="foot" pos="0 0 .03" euler="0 {math.degrees(SLOPE)} 0"><freejoint/>
  <geom type="box" size=".03 .03 .02" mass=".2"/></body>
</worldbody></mujoco>'''


def _creep(model):
    """Speed along the slope once the box has settled, m/s."""
    data = mujoco.MjData(model)
    data.xfrc_applied[1, 2] = -LOAD
    mujoco.mj_step(model, data, 400)
    start = data.qpos[:3].copy()
    mujoco.mj_step(model, data, 400)
    return math.dist(start, data.qpos[:3]) / (400 * model.opt.timestep)


def test_a_foot_on_a_slope_stops_creeping():
    model = mujoco.MjModel.from_xml_string(SCENE)
    before = _creep(model)
    _sticking_contacts(model)
    assert model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC
    assert before > .01
    assert _creep(model) < .2 * before


def test_a_robot_has_to_ask_for_them():
    config = dict(joints=['knee'], kp=[1.], kd=[1.], torque_limit=[1.])
    assert not JointPDCommand(config).sticking_contacts
    assert JointPDCommand(dict(config, sticking_contacts=True)).sticking_contacts
    with pytest.raises(ValueError):
        JointPDCommand(dict(config, sticking_contacts='yes'))
