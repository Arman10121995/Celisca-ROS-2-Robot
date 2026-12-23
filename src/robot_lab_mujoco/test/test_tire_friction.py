"""Directional tyre friction on MuJoCo wheel contacts (tire_friction.py, 2026-12-23)."""
import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robot_lab_mujoco.tire_friction import TireFriction  # noqa: E402

# A 1 kg locked wheel (axle along its own y) on a plane, turned by `yaw`.
WHEEL = """<mujoco><option timestep="0.002" integrator="%s"/><worldbody>
  <geom name="floor" type="plane" size="5 5 .1"/>
  <body name="wheel" pos="0 0 .1" euler="0 0 %g"><joint name="x" type="slide" axis="1 0 0"/>
    <joint name="y" type="slide" axis="0 1 0"/><joint name="z" type="slide" axis="0 0 1"/>
    <joint name="wheel_joint" axis="0 1 0" damping="1000"/>
    <geom type="cylinder" size=".1 .03" euler="90 0 0" mass="1"/></body></worldbody></mujoco>"""


def slides(yaw_deg, along_axle, share, axes=(1., .5, 1.)):
    """Whether a resting wheel breaks loose under a side force of `share` times its weight."""
    model = mujoco.MjModel.from_xml_string(WHEEL % ('Euler', yaw_deg))
    data = mujoco.MjData(model)
    tyres = TireFriction(model, data, ['wheel_joint'], axes)
    for step in range(1500):
        # Ramped, so the wheel does not hop; the slide joints turn with the body.
        data.qfrc_applied[1 if along_axle else 0] = share*9.81*min(max(step-200, 0)/500, 1.)
        tyres.step()
    return math.hypot(*data.qvel[:2]) > .1


@pytest.mark.parametrize('yaw', (0., 30., 100.))
def test_a_wheel_slides_sideways_at_the_authored_share_of_its_rolling_grip(yaw):
    assert not slides(yaw, along_axle=False, share=.9) and slides(yaw, along_axle=False, share=1.1)
    assert not slides(yaw, along_axle=True, share=.45) and slides(yaw, along_axle=True, share=.55)


def test_equal_ratios_leave_the_grip_alone_and_bad_tyres_are_refused():
    assert not slides(0., along_axle=True, share=.9, axes=(1., 1., 1.))
    model = mujoco.MjModel.from_xml_string(WHEEL % ('Euler', 0.))
    data = mujoco.MjData(model)
    with pytest.raises(ValueError, match='every rolling direction'):
        TireFriction(model, data, ['wheel_joint'], (1., .5, .8))
    with pytest.raises(ValueError, match='missing'):
        TireFriction(model, data, ['no_joint'], (1., .5, 1.))
    with pytest.raises(ValueError, match='RK4'):
        TireFriction(mujoco.MjModel.from_xml_string(WHEEL % ('RK4', 0.)), data, ['wheel_joint'], (1., .5, 1.))


def test_a_split_step_without_wheel_contacts_is_a_plain_step():
    model = mujoco.MjModel.from_xml_string(WHEEL % ('Euler', 0.))
    split, plain = mujoco.MjData(model), mujoco.MjData(model)
    tyres = TireFriction(model, split, ['wheel_joint'], (1., .5, 1.))
    for data in (split, plain):
        data.qpos[2] = 1.
        data.qvel[3] = 2.
    for _ in range(100):
        tyres.step()
        mujoco.mj_step(model, plain)
    assert np.array_equal(split.qpos, plain.qpos)
