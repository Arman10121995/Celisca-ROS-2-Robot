"""Velocity flight of native multirotors: allocation, takeoff, hover, landing and faults (R3.6)."""
import math

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip('mujoco')
from robot_lab_mujoco import native_flight  # noqa: E402
from robot_lab_mujoco.unitree_policy import file_digest  # noqa: E402

QUAD = '''<mujoco><option timestep=".005"/><worldbody><geom type="plane" size="20 20 .1"/>
<body name="quad" pos="0 0 .05"><freejoint/><geom type="box" size=".15 .15 .03" mass="1.2"/>
<site name="a" pos="-.14 -.18 .05"/><site name="b" pos="-.14 .18 .05"/>
<site name="c" pos=".14 .18 .05"/><site name="d" pos=".14 -.18 .05"/></body></worldbody>
<actuator><motor name="a" site="a" gear="0 0 1 0 0 -.02" ctrlrange="0 10"/>
<motor name="b" site="b" gear="0 0 1 0 0 .02" ctrlrange="0 10"/>
<motor name="c" site="c" gear="0 0 1 0 0 -.02" ctrlrange="0 10"/>
<motor name="d" site="d" gear="0 0 1 0 0 .02" ctrlrange="0 10"/></actuator></mujoco>'''


@pytest.fixture
def flight(tmp_path):
    path = tmp_path/'quad.xml'
    path.write_text(QUAD)
    contract = dict(schema_version=1, controller='flight', robot='test', native_model=str(path),
                    actuator_names=list('abcd'), simulation_dt=.005, command_limits=[1., 1., .6, 1.],
                    acceleration_limits=[1., 1., 1., 2.], max_position_lead_m=.5, max_command_tilt_rad=.35,
                    bandwidth_rad_s=dict(position=1.5, tilt=8., yaw=3.),
                    resources=[dict(path=str(path), sha256=file_digest(path))])

    def build(**changes):
        manifest = tmp_path/'locomotion.yaml'
        manifest.write_text(yaml.safe_dump({**contract, **changes}))
        model = mujoco.MjModel.from_xml_path(str(path))
        return native_flight.NativeFlight(model, mujoco.MjData(model), manifest, path)
    return build


def run(control, command, seconds):
    """command is [vx, vy, vz, yaw rate], or None for a silent publisher."""
    for _ in range(round(seconds / control.dt)):
        if command is not None:
            control.receive(command[0], command[1], command[3], command[2])
        control.before_step()
        mujoco.mj_step(control.model, control.data)
        control.after_step()


def test_allocation_reproduces_the_wrench_inside_the_limits(flight):
    control = flight()
    controls = native_flight.allocate(control.inverse, 12., np.array([.2, -.1, .01]), control.low, control.high)
    sites = control.model.site_pos
    assert controls.sum() == pytest.approx(12.)
    np.testing.assert_allclose([controls @ sites[:, 1], -controls @ sites[:, 0],
                                controls @ [-.02, .02, -.02, .02]], [.2, -.1, .01], atol=1e-9)


def test_saturation_keeps_thrust_and_gives_up_yaw_before_tilt(flight):
    control = flight()
    controls = native_flight.allocate(control.inverse, 12., np.array([.5, 0., 5.]), control.low, control.high)
    assert controls.sum() == pytest.approx(12.)
    assert controls @ control.model.site_pos[:, 1] == pytest.approx(.5)
    assert np.all(controls >= 0) and np.all(controls <= 10)


def test_motors_stay_off_until_an_upward_command(flight):
    control = flight()
    run(control, (.5, 0., 0., 0.), .5)
    assert control.status == 'landed' and not np.any(control.data.ctrl)
    run(control, (0., 0., .5, 0.), 2.)
    assert control.flying and control.data.qpos[2] > .5


def test_it_follows_commands_hovers_without_a_publisher_and_lands(flight):
    control = flight()
    run(control, (0., 0., .5, 0.), 3.)
    run(control, (0., 0., 0., 0.), 2.)
    start = control.data.qpos[:3].copy()
    run(control, (.5, 0., 0., 0.), 4.)
    np.testing.assert_allclose(control.data.qpos[:3] - start, [1.88, 0., 0.], atol=.2)
    run(control, (0., 0., 0., .5), 2.)
    yaw = 2 * math.atan2(control.data.qpos[6], control.data.qpos[3])
    assert yaw == pytest.approx(.94, abs=.1)
    control.last_command = None
    run(control, None, 3.)
    held = control.data.qpos[:3].copy()
    run(control, None, 2.)
    np.testing.assert_allclose(control.data.qpos[:3], held, atol=.02)
    assert control.status == 'hovering'
    run(control, (0., 0., -.4, 0.), 6.)
    assert control.status == 'landed' and not control.fault and not np.any(control.data.ctrl)


def test_a_stop_does_not_overshoot_with_a_slow_tilt_loop(flight):
    """The Crazyflie's motors allow only a slow tilt loop, and without the expected lag every stop ran past its point."""
    control = flight(bandwidth_rad_s=dict(position=.4, tilt=2., yaw=.8), acceleration_limits=[.1, .1, .3, .15])
    run(control, (0., 0., .3, 0.), 4.)
    run(control, (0., 0., 0., 0.), 6.)
    run(control, (.3, 0., 0., 0.), 10.)
    assert control.data.qvel[0] == pytest.approx(.3, abs=.01)
    farthest = control.data.qpos[0]
    for _ in range(150):
        run(control, (0., 0., 0., 0.), .1)
        farthest = max(farthest, control.data.qpos[0])
    assert farthest - control.data.qpos[0] < .01


def test_a_blocked_vehicle_does_not_wind_its_reference_away(flight):
    control = flight()
    run(control, (0., 0., .5, 0.), 1.)
    before = control.data.qpos.copy()
    for _ in range(1000):      # the plant is held still
        control.receive(1., 0., 0.)
        control.before_step()
        control.data.qpos[:] = before
    assert np.linalg.norm(control.reference - before[:3]) <= .5 + 1e-9


def test_faults_stop_the_motors_until_reset(flight):
    control = flight()
    run(control, (0., 0., .5, 0.), .5)
    control.data.qpos[3:7] = [math.cos(.6), math.sin(.6), 0., 0.]
    control.before_step()
    assert 'Tilt' in control.fault and not np.any(control.data.ctrl)
    assert not control.receive(0., 0., 0., .5)
    control.reset()
    assert control.receive(0., 0., 0., .5) and not control.fault
    assert not control.receive(0., 0., 0., math.nan) and control.fault


def test_other_contracts_are_refused(flight):
    for change in (dict(controller='unitree'), dict(actuator_names=list('abc')), dict(command_limits=[1., 1., 1.]),
                   dict(max_command_tilt_rad=1.2), dict(simulation_dt=.02), dict(native_model='/elsewhere.xml')):
        with pytest.raises(ValueError):
            flight(**change)
