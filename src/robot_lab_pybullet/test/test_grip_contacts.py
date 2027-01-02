from unittest.mock import Mock

import pytest

from robot_lab_pybullet.grip_contacts import GripContacts, set_grip_friction


def test_force_reader_distinguishes_pad_points_from_the_same_links_hull(tmp_path):
    bullet = pytest.importorskip('pybullet')
    trimesh = pytest.importorskip('trimesh')
    plant = Mock(wraps=bullet)
    mesh = tmp_path / 'left pad.stl'
    trimesh.creation.box(extents=(.002, .02, .02)).export(mesh)
    urdf = f'''<robot name="gripper">
      <link name="left"><collision name="left_pad">
        <origin xyz="0 .03 0" rpy="0 0 1.57079632679"/>
        <geometry><mesh filename="{mesh.as_uri()}"/></geometry>
      </collision></link>
      <link name="right"><collision name="right_pad">
        <geometry><box size=".002 .02 .02"/></geometry>
      </collision></link>
    </robot>'''
    reader = GripContacts(plant, 4, {'left': 2, 'right': 3}, urdf,
                          {'left': 'left_pad', 'right': 'right_pad'})
    yaw = bullet.getQuaternionFromEuler((0., 0., 1.57))
    identity = (0., 0., 0., 1.)
    plant.getLinkState.side_effect = lambda _body, index, **_: (
        None, None, None, None, (1., 2., .5), yaw) if index == 2 else (
        None, None, None, None, (1., 2., .5), identity)

    def contact(object_id, link, point, force):
        return (0, 4, object_id, link, -1, point, None, None, None, force)

    on_left_pad, _ = bullet.multiplyTransforms((1., 2., .5), yaw, (.008, .031, 0.), identity)
    on_left_hull, _ = bullet.multiplyTransforms((1., 2., .5), yaw, (0., .039, 0.), identity)
    plant.getContactPoints.return_value = [
        contact(8, 2, on_left_pad, 1.5), contact(8, 2, on_left_hull, 12.),
        contact(8, 3, (1.001, 2., .5), 2.), contact(12, 3, (1.001, 2., .5), 30.),
        contact(9, 1, (1., 2., .5), 10.),
    ]
    measurement = reader.measure({'block': 8, 'other': 9}, 3.5)
    centers = measurement.pop('pad_center_m')
    assert set(centers) == {'block'}
    assert centers['block']['right'] == pytest.approx([.001, 0., 0.], abs=1e-6)
    # A stronger contact on the jaw hull must not shift the pad reading.
    assert sorted(map(abs, centers['block']['left'])) == pytest.approx([0., .001, .008], abs=1e-6)
    assert measurement == {
        'sim_time_s': 3.5,
        'normal_force_n': {'block': {'left': 1.5, 'right': 2.}, 'other': {'left': 0., 'right': 0.}},
        'non_pad_jaw_normal_force_n': {'block': {'left': 12., 'right': 0.}, 'other': {'left': 0., 'right': 0.}},
    }
    plant.getContactPoints.return_value.append(contact(8, 3, (1.001, 2.008, .5), 6.))
    center = reader.measure({'block': 8}, 3.6)['pad_center_m']['block']['right']
    assert center == pytest.approx([.001, .006, 0.], abs=1e-6)


def _swing_after_pinch(settings):
    """Pinch a bar 3 cm beside its centre of mass and return how far it drops and turns about the closing axis.

    The third value describes the grip at the end, for the message of a failed test.
    """
    direct = pytest.importorskip('pybullet').DIRECT
    # Every call goes to this world, also when another test left a client open.
    bullet = pytest.importorskip('pybullet_utils.bullet_client').BulletClient(direct)
    try:
        bullet.setTimeStep(1. / 240.)
        # Round pads: tilted or curved fingertips touch at one point, where only torsional friction resists turning.
        pad = bullet.createCollisionShape(bullet.GEOM_SPHERE, radius=.01)
        # The pad links slide along y towards the bar from a fixed base.
        gripper = bullet.createMultiBody(
            0., basePosition=(0., 0., 1.), linkMasses=[.1, .1], linkCollisionShapeIndices=[pad, pad],
            linkVisualShapeIndices=[-1, -1], linkPositions=[(0., .0305, 0.), (0., -.0305, 0.)],
            linkOrientations=[(0., 0., 0., 1.)] * 2, linkInertialFramePositions=[(0., 0., 0.)] * 2,
            linkInertialFrameOrientations=[(0., 0., 0., 1.)] * 2, linkParentIndices=[0, 0],
            linkJointTypes=[bullet.JOINT_PRISMATIC] * 2, linkJointAxis=[(0., -1., 0.), (0., 1., 0.)])
        for link in (0, 1):
            bullet.changeDynamics(gripper, link, lateralFriction=1.)
            bullet.setJointMotorControl2(gripper, link, bullet.VELOCITY_CONTROL, targetVelocity=.05, force=20.)
        if settings:
            set_grip_friction(bullet, gripper, {'left': 0, 'right': 1}, settings)
        bar = bullet.createMultiBody(
            .1, bullet.createCollisionShape(bullet.GEOM_BOX, halfExtents=(.06, .02, .01)), basePosition=(.03, 0., 1.))
        bullet.changeDynamics(bar, -1, lateralFriction=1., frictionAnchor=True)
        # Close before gravity acts, so that only the held part is judged and not how the pads arrive.
        for gravity in (0., -9.81):
            bullet.setGravity(0., 0., gravity)
            for _ in range(240):
                bullet.stepSimulation()
        position, orientation = bullet.getBasePositionAndOrientation(bar)
        grip = {'bar_m': position, 'pad_travel_m': [bullet.getJointState(gripper, link)[0] for link in (0, 1)],
                'contacts_point_m_force_n': [(c[3], c[5], c[9]) for c in bullet.getContactPoints(gripper, bar)]}
        return position[2] - 1., abs(bullet.getEulerFromQuaternion(orientation)[1]), grip
    finally:
        bullet.disconnect()


def test_grip_torsion_stops_a_part_swinging_about_the_closing_axis():
    _, free, free_grip = _swing_after_pinch(None)
    drop, held, held_grip = _swing_after_pinch({'links': ['left', 'right'], 'torsion': .005})
    assert free > .3, free_grip
    assert held < .05 and abs(drop) < .003, held_grip


@pytest.mark.parametrize('settings', [
    None, {}, {'links': ['left', 'right']}, {'links': ['left', 'left'], 'torsion': .005},
    {'links': ['left', 'missing'], 'torsion': .005}, {'links': ['left', 'base'], 'torsion': .005},
    {'links': 'lr', 'torsion': .005}, {'links': ['left', 'right'], 'torsion': 0.},
    {'links': ['left', 'right'], 'torsion': True}, {'links': ['left', 'right'], 'torsion': float('nan')}])
def test_grip_friction_refuses_incomplete_settings(settings):
    plant = Mock()
    with pytest.raises(ValueError, match='pybullet_grip_pads'):
        set_grip_friction(plant, 4, {'left': 0, 'right': 1, 'base': -1}, settings)
    plant.changeDynamics.assert_not_called()
