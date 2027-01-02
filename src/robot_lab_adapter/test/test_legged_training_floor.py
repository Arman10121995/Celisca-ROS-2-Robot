"""The training floor of a vendor MJCF; build_model_xml reads the installed packages, but needs no PyTorch."""
import types
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip('ament_index_python')
import robot_lab_adapter.legged_training as training  # noqa: E402
from robot_lab_adapter.legged_templates import TEMPLATES  # noqa: E402

# Menagerie's Barkour v0 switches contacts off in the unnamed default class: r1 fell through the floor.
NATIVE = """
<mujoco>
  <compiler angle="radian"/>
  <default><geom contype="0" conaffinity="0"/><default class="foot"/></default>
  <worldbody>
    <body name="torso"><freejoint/>
      <geom class="foot" type="box" size=".1 .1 .1"/>
      <body name="leg"><joint name="hip"/><geom class="foot" size=".02"/></body>
    </body>
  </worldbody>
  <actuator><position name="hip" joint="hip" kp="3"/></actuator>
</mujoco>"""


def test_the_training_floor_collides_when_the_native_default_does_not(monkeypatch, tmp_path):
    (tmp_path / 'robot.xml').write_text(NATIVE)
    monkeypatch.setattr(training, 'robot_profiles', lambda: {'bot': dict(native_mjcf=str(tmp_path / 'scene.xml'))})
    monkeypatch.setitem(TEMPLATES, 'bot', dict(native=dict(model='robot.xml')))
    contract = types.SimpleNamespace(
        dt=.004, decimation=5, num_dofs=1, wheel_indices=[], rl_kp=[20.], rl_kd=[.5], torque_limits=[5.],
        default_dof_pos=[.1], training_joint_names=lambda: ['hip'])
    root = ET.fromstring(training.build_model_xml('bot', contract))
    floor = root.find(".//geom[@name='training_floor']")
    assert (floor.get('contype'), floor.get('conaffinity')) == ('1', '1')
