"""The softer grip of a linkage gripper changes its finger servos and pads, and nothing else."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

mujoco = pytest.importorskip('mujoco')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.mujoco_spawner import _soft_grip  # noqa: E402

SCENE = '''<mujoco><worldbody>
<body name="arm"><joint name="arm" axis="0 0 1"/><geom name="arm" size=".02" mass="1"/>
  <body name="left"><joint name="left" axis="0 0 1"/><geom name="left_pad" size=".01" mass=".1"/>
    <geom name="left_visual" size=".01" mass="0" contype="0" conaffinity="0"/></body>
  <body name="right"><joint name="right" axis="0 0 1"/><geom name="right_pad" size=".01" mass=".1"/></body>
  <body name="spring"><joint name="spring" axis="0 0 1"/><geom name="spring" size=".01" mass=".1"/></body></body>
</worldbody><actuator>
<position name="arm_articulation" joint="arm" kp="300" kv="20" forcerange="-9 9"/>
<position name="left_articulation" joint="left" kp="80" kv="3" forcerange="-2 2"/>
<position name="right_articulation" joint="right" kp="80" kv="3" forcerange="-2 2"/></actuator></mujoco>'''
SOFT = {'stiffness': 40., 'pad_time_constant': .008}


def contract(settings=SOFT, drivers=('left',)):
    return SimpleNamespace(config={'mujoco_soft_grip': settings, 'grip_aperture': {name: [] for name in drivers}},
                           couplings={'right': {'joint': 'left'}, 'spring': {'joint': 'left', 'passive': True}})


def test_only_the_finger_servos_and_pads_soften():
    model = mujoco.MjModel.from_xml_string(SCENE)
    limits, solref = model.actuator_forcerange.copy(), model.geom('arm').solref.copy()
    _soft_grip(model, contract(), ['left', 'right'])
    assert model.actuator_gainprm[:, 0].tolist() == [300., 40., 40.]
    assert model.actuator_biasprm[:, 1].tolist() == [-300., -40., -40.]
    assert model.actuator_biasprm[:, 2].tolist() == [-20., -3., -3.]   # the damping stays
    assert (model.actuator_forcerange == limits).all()
    assert model.geom('left_pad').solref[0] == model.geom('right_pad').solref[0] == .008
    assert (model.geom('arm').solref == solref).all() and (model.geom('left_visual').solref == solref).all()


def test_a_hand_without_the_setting_keeps_its_servos():
    model = mujoco.MjModel.from_xml_string(SCENE)
    _soft_grip(model, SimpleNamespace(config={}, couplings={}), ['left'])
    assert model.actuator_gainprm[:, 0].tolist() == [300., 80., 80.]


@pytest.mark.parametrize('settings, drivers, pads', [
    ({'stiffness': 40.}, ('left',), ['left']), ({**SOFT, 'stiffness': 0.}, ('left',), ['left']),
    ({**SOFT, 'pad_time_constant': True}, ('left',), ['left']), (40., ('left',), ['left']),
    (SOFT, ('left',), []), (SOFT, (), ['left'])])
def test_incomplete_settings_are_refused(settings, drivers, pads):
    with pytest.raises(ValueError, match='mujoco_soft_grip'):
        _soft_grip(mujoco.MjModel.from_xml_string(SCENE), contract(settings, drivers), pads)
