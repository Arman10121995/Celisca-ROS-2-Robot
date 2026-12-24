"""Coupled fingers follow their driver closely only when the overlay asks for it."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

mujoco = pytest.importorskip('mujoco')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from robot_lab_mujoco.mujoco_spawner import _add_mechanical_couplings  # noqa: E402

FINGERS = '''<mujoco><option integrator="implicitfast"/><worldbody>
<body name="a"><joint name="knuckle" axis="0 1 0" armature="0.005"/><geom type="capsule" size="0.005 0.02" mass="0.05"/></body>
<body name="b" pos="0 0.1 0"><joint name="tip" axis="0 1 0" armature="0.001"/><geom type="capsule" size="0.005 0.02" mass="0.04"/></body>
</worldbody><actuator><position joint="knuckle" kp="80" kv="2"/></actuator></mujoco>'''


def lag(**config):
    """Tip angle behind the knuckle (rad) with 0.5 N m on the tip."""
    contract = SimpleNamespace(config=config, couplings={
        'tip': {'joint': 'knuckle', 'multiplier': 1., 'offset': 0., 'mechanical': True}})
    model = mujoco.MjModel.from_xml_string(_add_mechanical_couplings(FINGERS, contract))
    data = mujoco.MjData(model)
    for _ in range(1000):
        data.joint('tip').qfrc_applied[0] = -.5
        mujoco.mj_step(model, data)
    return float(data.joint('knuckle').qpos[0] - data.joint('tip').qpos[0])


def test_stiff_couplings_are_opt_in_and_keep_the_pad_parallel():
    stiff = abs(lag(mujoco_stiff_couplings=True))
    assert stiff < .001 and lag() > 10*stiff
