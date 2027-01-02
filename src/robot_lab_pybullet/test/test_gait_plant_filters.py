"""Collision groups of the gait plant's world: static bodies stay apart, all else collides."""
import pytest

from robot_lab_pybullet.gait_plant import GaitPlant

URDF = '''<robot name="r"><link name="trunk"><inertial><mass value="1"/>
<inertia ixx=".01" iyy=".01" izz=".01" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><geometry><box size=".2 .2 .2"/></geometry></collision></link>
<link name="leg"><inertial><mass value=".1"/>
<inertia ixx=".001" iyy=".001" izz=".001" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><geometry><box size=".1 .1 .2"/></geometry></collision></link>
<joint name="hip" type="revolute"><parent link="trunk"/><child link="leg"/><axis xyz="1 0 0"/>
<limit lower="-1" upper="1" effort="5" velocity="2"/></joint></robot>'''


def test_static_bodies_do_not_touch_each_other(tmp_path):
    p = pytest.importorskip('pybullet')
    (tmp_path / 'r.urdf').write_text(URDF)
    client = p.connect(p.DIRECT)  # the only client, so module calls use it
    try:
        p.setGravity(0, 0, -9.81)

        def box(mass, half, position):
            return p.createMultiBody(mass, p.createCollisionShape(p.GEOM_BOX, halfExtents=half), -1, position)
        floor = box(0, [3, 3, .1], [0, 0, -.1])
        wall = box(0, [.1, 3, 1], [2, 0, .5])
        loose = box(1, [.1, .1, .1], [1, 0, .15])
        upper = box(1, [.1, .1, .1], [1, 0, .4])
        robot = p.loadURDF(str(tmp_path / 'r.urdf'), [0, 0, .15])
        plant = GaitPlant(p, robot, URDF, dict(joints=['hip'], default=[0.], torque_limit=[5.]), {})
        for _ in range(400):
            plant.step(0.)
            p.stepSimulation()
        assert not p.getContactPoints(floor, wall)
        for pair in ((robot, floor), (loose, floor), (upper, loose)):
            assert p.getContactPoints(*pair), pair
        assert not p.getContactPoints(robot, robot)
        assert plant.forces()['body'] == pytest.approx(1.1 * 9.81, rel=.05)
        # The terrain ray passes the robot; the lidar's ray still sees every body.
        assert plant.ray([0, 0, 1.], 2.) == pytest.approx(1., abs=.005)
        assert plant.ray([1, 0, 1.], 2.) == pytest.approx(.6, abs=.005)
        hits = p.rayTestBatch([[1.5, 0, .5], [1, -1, .1], [0, -1, .1]], [[3, 0, .5], [1, 1, .1], [0, 1, .1]])
        assert [hit[0] for hit in hits] == [wall, loose, robot]
    finally:
        p.disconnect(client)


def test_compliant_foot_leaves_body_rigid_and_forces_instantaneous(tmp_path):
    p = pytest.importorskip('pybullet')
    path = tmp_path / 'r.urdf'
    path.write_text(URDF)
    client = p.connect(p.DIRECT)
    try:
        robot = p.loadURDF(str(path), [0, 0, .15])
        config = dict(joints=['hip'], default=[0.], torque_limit=[5.],
                      sole_contact=dict(stiffness_n_m=8000., damping_ns_m=90.))
        body_material = p.getDynamicsInfo(robot, -1)[8:10]
        plant = GaitPlant(p, robot, URDF, config, {'left': {'foot': 'leg'}})
        assert p.getDynamicsInfo(robot, 0)[8:10] == pytest.approx((90., 8000.))
        assert p.getDynamicsInfo(robot, -1)[8:10] == body_material
        assert not plant.averaged
        for probes in ({}, {'base': {'foot': 'trunk'}}):
            with pytest.raises(ValueError, match='distinct foot probes'):
                GaitPlant(p, robot, URDF, config, probes)
        config['sole_contact']['damping_ns_m'] = float('nan')
        with pytest.raises(ValueError, match='positive material'):
            GaitPlant(p, robot, URDF, config, {'left': {'foot': 'leg'}})
    finally:
        p.disconnect(client)
