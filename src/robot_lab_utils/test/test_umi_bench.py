"""The bench-mounted UMI gripper (R5.8, 2026-12-23): the Menagerie MJCF read as data, two equal slides."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils import umi_bench as bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCES = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/mujoco_menagerie')
MODEL = 'umi_gripper/umi_gripper.xml'


def synthetic_model():
    """The source's shape: positioning joints, visual parts, two base meshes and two finger holders on slides."""
    fingers = ''.join(
        '<body name="%s_finger_holder" quat="1 1 0 0"><geom class="screw"/><inertial pos="0 .1 0" quat="1 0 0 0" mass="0.08" '
        'diaginertia="1e-4 1e-4 2e-5"/><joint name="%s_finger_joint" axis="%d 0 0" class="finger_slide"/>'
        '<geom mesh="%s_finger" class="visual"/><geom pos="0 .07 0" quat="0 0 -1 1" mesh="%s_finger" class="collision"/></body>' % (
            side, side, sign, side, side) for side, sign in (('left', 1), ('right', -1)))
    return ('<mujoco model="umi_gripper"><compiler meshdir="assets"/><asset><mesh file="base_link.stl"/><mesh file="gopro.stl"/>'
            '<mesh file="left_finger.stl"/><mesh file="right_finger.stl"/></asset><default><default class="finger_slide">'
            '<joint type="slide" stiffness="100" damping="10.1" range="0 0.05"/></default></default><worldbody>'
            '<body quat="-1 1 0 0"><joint name="gripper_joint_x" class="gripper_slide"/><geom mesh="base_link" class="visual"/>'
            '<geom mesh="base_link" class="collision"/><geom pos="0 -.08 0" quat="0 0 -1 1" mesh="gopro" class="collision"/>'
            + fingers + '</body></worldbody></mujoco>')


def test_the_model_is_read_as_data_with_two_equal_slides(tmp_path):
    description = bench.bench_description(synthetic_model(), tmp_path)
    assert fixed_to_world(description) and 'gripper_joint_x' not in description
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = bench.articulation(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {bench.LIFT, *bench.FINGER_JOINTS} and not adapter.couplings
    assert adapter.grip == bench.FINGER_JOINTS and contract['isaac_joint_armature'] == dict.fromkeys(bench.FINGER_JOINTS, .1)
    left, right = (contract['joints'][name] for name in bench.FINGER_JOINTS)
    assert left == right and left['effort'] == bench.FINGER_EFFORT and (left['lower'], left['upper']) == (0., .05)
    assert left['kd'] == pytest.approx(8*math.sqrt(bench.FINGER_EFFORT), abs=1e-6)
    joints = {j.get('name'): j for j in ET.fromstring(description).findall('joint')}
    assert [joints[n].get('type') for n in bench.FINGER_JOINTS] == ['prismatic']*2
    assert [joints[n].find('axis').get('xyz') for n in bench.FINGER_JOINTS] == ['1 0 0', '-1 0 0']


def test_an_unknown_model_is_refused():
    model = synthetic_model()
    with pytest.raises(ValueError, match='umi_gripper model'):
        bench.source_urdf(model.replace('model="umi_gripper"', 'model="other"'))
    with pytest.raises(ValueError, match='base meshes'):
        bench.source_urdf(model.replace('mesh="gopro"', 'mesh="base_link"'))
    with pytest.raises(ValueError, match='finger joint'):
        bench.source_urdf(model.replace('type="slide"', 'type="hinge"'))


def test_both_fingers_squeeze_the_block_alike():
    assert bench.GRASP == bench.GRASP_STAGES[-1] and len(bench.GRASP_SECONDS) == len(bench.GRASP_STAGES)
    for stage in bench.GRASP_STAGES:
        assert stage['left_finger_joint'] == stage['right_finger_joint'] < .05
    # The pads start 41.7 mm from the centre: short of the 40 mm block's faces first, past them at the end.
    assert bench.GRASP_STAGES[0]['left_finger_joint'] < .0417-.02 < bench.GRASP['left_finger_joint']


@pytest.mark.skipif(not list(SOURCES.glob('*/'+MODEL)), reason='pinned Menagerie checkout not provisioned')
def test_pinned_source_matches_the_compiled_model(tmp_path):
    mujoco = pytest.importorskip('mujoco')
    path = next(SOURCES.glob('*/'+MODEL))
    text = path.read_text()
    description = bench.bench_description(text, path.parent)
    model = tmp_path/'robot.urdf'; model.write_text(description)
    URDFArticulation(bench.articulation(description), description, model)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    robot = ET.fromstring(description)
    ET.SubElement(ET.SubElement(robot, 'mujoco'), 'compiler', strippath='false', fusestatic='false', balanceinertia='false')
    models = mujoco.MjModel.from_xml_path(str(path)), mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))
    bases = 1, models[1].body(bench.BASE).id
    clouds = []
    for m, base in zip(models, bases):
        data = mujoco.MjData(m)
        for name in bench.FINGER_JOINTS:
            data.qpos[m.joint(name).qposadr[0]] = .02
        mujoco.mj_forward(m, data)
        rotation = data.xmat[base].reshape(3, 3)
        boxes = {}
        for geom in range(m.ngeom):
            if m.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH or not m.geom_contype[geom]:
                continue
            mesh = m.geom_dataid[geom]
            points = m.mesh_vert[m.mesh_vertadr[mesh]:m.mesh_vertadr[mesh]+m.mesh_vertnum[mesh]]
            points = points @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
            points = (points-data.xpos[base]) @ rotation
            boxes[m.mesh(mesh).name] = [*points.min(0), *points.max(0)]
        clouds.append(boxes)
    assert set(clouds[0]) == set(clouds[1]) and len(clouds[0]) == 6
    for name, box in clouds[0].items():
        assert clouds[1][name] == pytest.approx(box, abs=1e-5)
    for name, base in (('base', None), *((h, h) for h in bench.HOLDERS)):
        a, b = (models[i].body(base).id if base else bases[i] for i in (0, 1))
        assert models[1].body_mass[b] == pytest.approx(models[0].body_mass[a], rel=1e-4)
        assert models[1].body_inertia[b] == pytest.approx(models[0].body_inertia[a], rel=1e-3)
