"""MuJoCo quadrotor plant for PX4's simulator interface: physics and frame conventions (R5.11)."""
import math

import numpy as np
import pytest

mujoco = pytest.importorskip('mujoco')
from robot_lab_adapter import px4_mujoco_plant as px


def airborne_plant():
    plant = px.Plant('', (0., 0., 5.))           # 5 m up: no ground contact during the test
    plant.armed = True
    return plant


def hover_command():
    omega = math.sqrt(px.MASS * 9.81 / 4 / px.MOTOR_CONSTANT)
    return (omega - px.OMEGA_ZERO) / px.OMEGA_SCALE


def run(plant, command, seconds):
    plant.command = np.asarray(command, dtype=float)
    for _ in range(int(seconds / px.DT)):
        plant.step()


def test_hover_command_balances_weight():
    plant = airborne_plant()
    u = hover_command()
    assert 0.55 < u < 0.8                                    # PX4's Iris hovers near 0.7 throttle
    run(plant, [u] * 4, .3)                                  # motors spin up (12.5 ms time constant)
    v0 = plant.velocity()[2]                                 # the brief fall while spinning up stays as velocity
    run(plant, [u] * 4, 1.)
    assert abs(plant.velocity()[2] - v0) < .05               # balanced: no vertical acceleration


def test_rotor_differentials_follow_px4_allocation_conventions():
    u = hover_command()
    plant = airborne_plant()
    run(plant, [u] * 4, .3)
    right = [u + .05 if ry > 0 else u - .05 for _, ry, _ in px.ROTORS_FRD]    # FRD +y is right
    run(plant, right, .15)
    roll_frd = px.flu_to_frd(plant.body_rates())[0]
    assert roll_frd < -.1                                    # right side up: negative (left) roll in FRD

    plant = airborne_plant()
    run(plant, [u] * 4, .3)
    front = [u + .05 if rx > 0 else u - .05 for rx, _, _ in px.ROTORS_FRD]
    run(plant, front, .15)
    assert px.flu_to_frd(plant.body_rates())[1] > .1         # nose up: positive pitch in FRD

    plant = airborne_plant()
    run(plant, [u] * 4, .3)
    ccw = [u + .08 if km > 0 else u - .08 for _, _, km in px.ROTORS_FRD]
    run(plant, ccw, .3)
    assert px.flu_to_frd(plant.body_rates())[2] > .05        # CCW rotors faster: body yaws clockwise (FRD +z)


def test_resting_sensors_report_gravity_and_home():
    plant = px.Plant('', (0., 0., 0.))
    for _ in range(200):
        plant.step()
    sensors = plant.sensors()
    sensors = plant.sensors()
    assert sensors['accel'][2] == pytest.approx(-9.81, abs=.2)       # FRD: specific force points up = -z
    assert np.linalg.norm(sensors['gyro']) < .02
    # Body x faces east (ENU world): north field -> FRD -y, east -> +x, down -> +z.
    north, east, down = px.MAG_NED
    assert sensors['mag'] == pytest.approx([east, -north, down], abs=.005)
    gps = plant.gps()
    assert gps['lat'] == pytest.approx(px.HOME['lat'] * 1e7, abs=20)
    assert sensors['pressure'] == pytest.approx(px.pressure_hpa(px.HOME['alt']), abs=.3)


def test_world_meshes_load_relative_to_the_world_file_and_block_the_vehicle(tmp_path):
    """Checked-in worlds name their meshes relative to themselves."""
    pytest.importorskip('rclpy')
    (tmp_path / 'assets').mkdir()
    corners = [(x, y, z) for x in (-2, 2) for y in (-2, 2) for z in (0, 1)]
    faces = [(1, 2, 4), (1, 4, 3), (5, 7, 8), (5, 8, 6), (1, 5, 6), (1, 6, 2),
             (3, 4, 8), (3, 8, 7), (1, 3, 7), (1, 7, 5), (2, 6, 8), (2, 8, 4)]
    (tmp_path / 'assets/block.obj').write_text(
        ''.join('v %g %g %g\n' % c for c in corners) + ''.join('f %d %d %d\n' % f for f in faces))
    world = tmp_path / 'world.xml'
    world.write_text('<mujoco><asset><mesh name="block" file="assets/block.obj"/></asset><worldbody>'
                     '<geom type="plane" size="5 5 0.1"/><geom type="mesh" mesh="block"/>'
                     '<body name="loose" pos="4 4 1"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>')
    plant = px.Plant(str(world), (0., 0., 1.5))
    for _ in range(int(2. / px.DT)):
        plant.step()
    position, _ = plant.pose()                                                # the vehicle, not the loose ball
    assert np.allclose(position, (0., 0., 1. + px.REST_HEIGHT_M), atol=.02)      # on the block, not in it


@pytest.mark.parametrize('tilt', [0., .2, -.35])
def test_vehicle_rests_still_on_a_mesh_floor(tmp_path, tilt):
    """PX4 takes off only while its heading holds still; 0.5 deg/s was too much."""
    (tmp_path / 'floor.obj').write_text(
        'v -7 -5 0\nv 9 -5 0\nv 9 6 0\nv -7 6 0\nv -7 -5 -1\nv 9 -5 -1\nv 9 6 -1\nv -7 6 -1\n'
        'f 1 2 3\nf 1 3 4\nf 5 7 6\nf 5 8 7\nf 1 5 6\nf 1 6 2\nf 2 6 7\nf 2 7 3\nf 3 7 8\nf 3 8 4\nf 4 8 5\nf 4 5 1\n')
    world = tmp_path / 'world.xml'
    world.write_text('<mujoco><asset><mesh name="floor" file="floor.obj"/></asset>'
                     '<worldbody><geom type="mesh" mesh="floor"/></worldbody></mujoco>')
    model, data = px.build_model(str(world), (0., 0., 0.))
    if tilt:
        data.qpos[2] += .3
        data.qpos[3:7] = math.cos(tilt / 2), math.sin(tilt / 2), 0., 0.
    gyro = []
    for step in range(int(6. / px.DT)):
        mujoco.mj_step(model, data)
        if step * px.DT > 4.:
            gyro.append(np.linalg.norm(data.qvel[3:6]))
    assert data.qpos[2] == pytest.approx(px.REST_HEIGHT_M, abs=.005)
    assert np.mean(gyro) < math.radians(.2)


def test_vehicle_stands_on_the_takeoff_pad():
    """A world's pad is added to the scene, as it is to Gazebo's world."""
    plant = px.Plant('', (-6., -6., 1.72), takeoff_pad=(-6., -6., 1.72, 1.2, -.5))
    for _ in range(int(1. / px.DT)):
        plant.step()
    position, _ = plant.pose()
    assert np.allclose(position, (-6., -6., 1.72 + px.REST_HEIGHT_M), atol=.01)
