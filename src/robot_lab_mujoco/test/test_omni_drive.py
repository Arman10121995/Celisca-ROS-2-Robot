"""The omnidirectional drive against a three-wheeled model with real rollers (R3.6)."""
import math

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
from robot_lab_mujoco import omni_drive  # noqa: E402
from robot_lab_mujoco.unitree_policy import file_digest  # noqa: E402


def base_xml():
    """A disc on three 5 cm wheels; ten free rollers on each rim, contact radius 5 cm."""
    wheels, motors = '', ''
    for wheel in range(3):
        angle = 2 * math.pi * wheel / 3
        x, y = .15 * math.cos(angle), .15 * math.sin(angle)
        rollers = ''
        for roller in range(10):
            r = 2 * math.pi * roller / 10
            rollers += (f'<body pos="0 {.04 * math.cos(r)} {.04 * math.sin(r)}">'
                        f'<joint name="roller{wheel}_{roller}" type="hinge" axis="0 {-math.sin(r)} {math.cos(r)}"/>'
                        '<geom type="sphere" size=".01" mass=".005"/></body>')
        wheels += (f'<body name="w{wheel}" pos="{x} {y} .05" euler="0 0 {math.degrees(angle)}">'
                   f'<joint name="wheel{wheel}" type="hinge" axis="1 0 0" armature=".001"/>'
                   f'<geom type="cylinder" size=".02 .005" euler="0 90 0" mass=".1"/>{rollers}</body>')
        motors += f'<velocity name="wheel{wheel}" joint="wheel{wheel}" kv="2" ctrlrange="-16 16"/>'
    return ('<mujoco><option timestep=".002" integrator="implicitfast"/><worldbody><geom type="plane" size="5 5 .1"/>'
            f'<body name="base" pos="0 0 0"><freejoint/><geom type="cylinder" size=".1 .02" pos="0 0 .08" mass="1"/>{wheels}'
            f'</body></worldbody><actuator>{motors}</actuator></mujoco>')


@pytest.fixture
def drive(tmp_path):
    path = tmp_path/'base.xml'
    path.write_text(base_xml())
    contract = dict(schema_version=1, controller='omni_drive', robot='test', native_model=str(path),
                    wheel_actuators=['wheel0', 'wheel1', 'wheel2'], contact_radius_m=.05,
                    command_limits=[.35, .35, 2.], acceleration_limits=[1., 1., 6.],
                    resources=[dict(path=str(path), sha256=file_digest(path))])

    def build(**changes):
        manifest = tmp_path/'locomotion.yaml'
        manifest.write_text(yaml.safe_dump({**contract, **changes}))
        model = mujoco.MjModel.from_xml_path(str(path))
        data = mujoco.MjData(model)
        return omni_drive.NativeOmniDrive(model, data, manifest, path)
    return build


def run(control, command, seconds, now=0.):
    for _ in range(int(seconds / control.dt)):
        if command is not None:
            control.receive(*command)
        control.before_step()
        mujoco.mj_step(control.model, control.data)
        control.after_step()


def test_wheel_matrix_turns_every_wheel_alike_for_yaw_and_balances_translation():
    angles = np.radians([0, 120, 240])
    axes = np.column_stack([np.cos(angles), np.sin(angles), np.zeros(3)])
    matrix = omni_drive.wheel_matrix(axes, .15 * axes, .05)
    np.testing.assert_allclose(matrix[:, 2], [-3.] * 3)
    np.testing.assert_allclose(matrix[:, :2].sum(axis=0), 0., atol=1e-12)
    np.testing.assert_allclose(np.linalg.norm(matrix[:, :2], axis=1), 20.)


@pytest.mark.parametrize('command', [(.2, 0., 0.), (0., -.2, 0.), (0., 0., 1.), (.15, .1, 0.)])
def test_the_base_moves_as_commanded(drive, command):
    control = drive()
    run(control, command, 1.)
    start, heading = control.data.qpos[:2].copy(), control.data.qpos[3:7].copy()
    run(control, command, 1.)
    turned = 2 * math.atan2(control.data.qpos[6], control.data.qpos[3]) - 2 * math.atan2(heading[3], heading[0])
    np.testing.assert_allclose(control.data.qpos[:2] - start, command[:2], atol=.03)
    assert turned == pytest.approx(command[2], abs=.1)
    assert control.status == 'driving' and not control.fault


def test_a_lost_publisher_stops_the_base(drive):
    control = drive()
    control.receive(.2, 0., 0., now=10.)
    np.testing.assert_allclose(control.current_command(now=10.4), [.2, 0., 0.])
    assert not np.any(control.current_command(now=10.6))
    run(control, None, 1.)
    assert control.status == 'stopped' and not np.any(control.data.ctrl)


def test_a_saturated_wheel_scales_the_whole_command(drive):
    control = drive(command_limits=[3., 3., 2.], acceleration_limits=[1e5] * 3)
    control.receive(3., 1., 0.)
    control.before_step()
    wheels = control.data.ctrl[control.actuators]
    assert np.max(np.abs(wheels)) == pytest.approx(16.)
    np.testing.assert_allclose(wheels / wheels[1], control.matrix @ [3., 1., 0.] / (control.matrix @ [3., 1., 0.])[1])


def test_faults_latch_until_reset(drive):
    control = drive()
    control.receive(math.nan, 0., 0.)
    assert control.fault and not control.receive(.1, 0., 0.)
    control.reset()
    control.data.qpos[3:7] = [math.cos(.6), math.sin(.6), 0., 0.]
    control.before_step()
    assert 'Tilt' in control.fault and not np.any(control.data.ctrl)


def test_other_contracts_are_refused(drive):
    for change in (dict(controller='unitree'), dict(wheel_actuators=['wheel0', 'wheel1']),
                   dict(command_limits=[.3, 0., 1.]), dict(native_model='/elsewhere.xml')):
        with pytest.raises(ValueError):
            drive(**change)
