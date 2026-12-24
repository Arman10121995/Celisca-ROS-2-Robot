"""A part gripped beside its centre of mass keeps its pose between firm pads."""
import math
from pathlib import Path
import sys

import pytest

mujoco = pytest.importorskip('mujoco')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.mujoco_spawner import GRASP_IMPRATIO, PAD_TIME_CONSTANT, _firm_pads  # noqa: E402

# NoSlip as in the arm_pick_place_offset map; without it the firm pads still let the part turn 0.7 deg/s here.
SCENE = '''<mujoco><option integrator="implicitfast" cone="elliptic" impratio="%g" timestep="0.002"
  noslip_iterations="10"/><worldbody>
<body name="left" pos="0 0.031 0"><joint name="l" type="slide" axis="0 -1 0"/>
  <geom name="left_pad" type="box" size="0.01 0.01 0.009" mass="0.1"/></body>
<body name="right" pos="0 -0.031 0"><joint name="r" type="slide" axis="0 1 0"/>
  <geom name="right_pad" type="box" size="0.01 0.01 0.009" mass="0.1"/></body>
<body name="part"><freejoint/>
  <geom type="cylinder" size="0.02 0.034" mass="0.02" friction="0.8 0.005 0.0001"/>
  <geom type="box" size="0.055 0.0305 0.01" pos="0.025 0 -0.043" mass="0.04"/></body>
</worldbody><equality><joint joint1="r" joint2="l"/></equality>
<actuator><motor joint="l"/><motor joint="r"/></actuator></mujoco>''' % GRASP_IMPRATIO


def held(firm):
    """(tilt degrees, pad penetration m) of the part after two seconds between 7 N pads."""
    model = mujoco.MjModel.from_xml_string(SCENE)
    if firm:
        _firm_pads(model, ['left', 'right'])
    data = mujoco.MjData(model)
    data.ctrl[:] = 7.
    model.opt.gravity[2] = 0.
    mujoco.mj_step(model, data, 250)
    model.opt.gravity[2] = -9.81
    mujoco.mj_step(model, data, 1000)
    part = model.body('part').id
    depth = -min((c.dist for c in data.contact), default=0.)
    return math.degrees(math.acos(min(1., data.xmat[part][8]))), depth


def test_firm_pads_hold_an_off_centre_part_level():
    soft, firm = held(False), held(True)
    assert firm[0] < 1. < soft[0]
    assert firm[1] < .0005 < soft[1]


def test_firm_pads_leave_friction_coefficients_alone():
    model = mujoco.MjModel.from_xml_string(SCENE)
    friction = model.geom_friction.copy()
    _firm_pads(model, ['left'])
    assert (model.geom_friction == friction).all()
    assert model.geom('left_pad').condim[0] == 4 and model.geom('right_pad').condim[0] == 3
    assert model.geom('left_pad').solref[0] == PAD_TIME_CONSTANT


def test_an_unknown_pad_link_is_refused():
    with pytest.raises(ValueError, match='mujoco_firm_pads'):
        _firm_pads(mujoco.MjModel.from_xml_string(SCENE), ['thumb'])
