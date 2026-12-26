"""The spawn clearance uses the robot's lowest point, not inflated link boxes."""
import pytest

p = pytest.importorskip('pybullet')
pytest.importorskip('rclpy')
from robot_lab_pybullet.pybullet_spawner import _lowest_point

URDF = '''<robot name="r"><link name="base"><inertial><origin xyz="0 0 0" rpy="{rpy}"/><mass value="5"/>
<inertia ixx="1" iyy="2" izz="2.5" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><origin xyz="0 0 0.3"/><geometry><box size="1 0.6 0.2"/></geometry></collision></link></robot>'''


@pytest.fixture
def client():
    p.connect(p.DIRECT)
    yield
    p.disconnect()


@pytest.mark.parametrize('rpy', ['0 0 0', '0.7 0.4 0.2'])
def test_lowest_point_ignores_the_inertia_frame(client, tmp_path, rpy):
    path = tmp_path/'r.urdf'
    path.write_text(URDF.format(rpy=rpy))
    robot = p.loadURDF(str(path), [0, 0, 1.0], flags=p.URDF_USE_INERTIA_FROM_FILE)
    before = p.getNumBodies()
    assert _lowest_point(robot) == pytest.approx(1.2, abs=2e-3)
    assert p.getNumBodies() == before


def test_the_boxes_alone_are_too_low(client, tmp_path):
    path = tmp_path/'r.urdf'
    path.write_text(URDF.format(rpy='0.7 0.4 0.2'))
    robot = p.loadURDF(str(path), [0, 0, 1.0], flags=p.URDF_USE_INERTIA_FROM_FILE)
    assert p.getAABB(robot)[0][2] < 1.1


def test_a_robot_without_collision_shapes(client, tmp_path):
    path = tmp_path/'r.urdf'
    path.write_text('<robot name="r"><link name="base"><inertial><mass value="1"/>'
                    '<inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>')
    robot = p.loadURDF(str(path), [0, 0, .5])
    assert _lowest_point(robot) == pytest.approx(.5, abs=.05)
