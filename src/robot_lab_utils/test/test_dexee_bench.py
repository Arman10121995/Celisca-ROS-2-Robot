"""The bench-mounted Shadow DEX-EE hand (R5.8, 2026-12-23): the Menagerie MJCF read as data, three fixed finger roots."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from robot_lab_utils import dexee_bench as bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world

SOURCES = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/mujoco_menagerie')
MODEL = 'shadow_dexee/shadow_dexee.xml'
PINNED = next(SOURCES.glob('*/'+MODEL), None)
needs_source = pytest.mark.skipif(PINNED is None, reason='pinned Menagerie checkout not provisioned')


def test_the_grasp_is_ordered_and_inside_the_home_joints():
    assert bench.GRASP == bench.GRASP_STAGES[-1] and len(bench.GRASP_SECONDS) == len(bench.GRASP_STAGES)
    assert set(bench.HOME) == set(bench.FINGER_JOINTS) and all(set(s) == set(bench.FINGER_JOINTS) for s in bench.GRASP_STAGES)
    # The two fingers mirror each other across the thumb's plane.
    for stage in (bench.HOME, *bench.GRASP_STAGES):
        assert stage['F1_J0'] == pytest.approx(-stage['F2_J0'], abs=.003)
        assert [stage['F1_J%d' % n] for n in (1, 2, 3)] == pytest.approx([stage['F2_J%d' % n] for n in (1, 2, 3)], abs=.003)
    # From home to the squeeze every finger's base flexion only closes.
    for finger in bench.FINGERS:
        flexion = [stage[finger+'_J1'] for stage in (bench.HOME, *bench.GRASP_STAGES)]
        assert flexion == sorted(flexion)


def test_an_unknown_model_is_refused():
    with pytest.raises(ValueError, match='shadow_dexee model'):
        bench.source_urdf('<mujoco model="other"><compiler meshdir="assets"/></mujoco>')
    with pytest.raises(ValueError, match='DEX-EE roots'):
        bench.source_urdf('<mujoco model="shadow_dexee"><compiler meshdir="assets"/><worldbody><body name="hand_base"/>'
                          '</worldbody></mujoco>')


@needs_source
def test_the_contract_declares_each_source_joint_limit(tmp_path):
    description = bench.bench_description(PINNED.read_text(), PINNED.parent)
    assert fixed_to_world(description)
    assert all(Path(m.get('filename')).is_file() for m in ET.fromstring(description).iter('mesh'))
    model = tmp_path/'robot.urdf'; model.write_text(description)
    contract = bench.articulation(description)
    adapter = URDFArticulation(contract, description, model)
    assert set(adapter.masters) == {bench.LIFT, *bench.FINGER_JOINTS} and not adapter.couplings and adapter.grip == bench.GRIP
    assert contract['spawn_at_home'] is True and {n: contract['home'][n] for n in bench.FINGER_JOINTS} == bench.HOME
    for name in bench.FINGER_JOINTS:
        entry = contract['joints'][name]
        assert entry['effort'] == bench.JOINT_EFFORT[int(name[-1])] and entry['max_velocity'] == .35
        assert entry['kd'] == pytest.approx(8*math.sqrt(entry['effort']), abs=1e-6)
        for stage in bench.GRASP_STAGES:
            assert entry['lower'] <= stage[name] <= entry['upper']


@needs_source
def test_pinned_source_keeps_its_masses_and_finger_kinematics(tmp_path):
    # Bodies only: MuJoCo caches meshes by file within a process and the source turns some of them (refquat), so mesh
    # geometry from the two models cannot be compared here.
    mujoco = pytest.importorskip('mujoco')
    robot = ET.fromstring(bench.bench_description(PINNED.read_text(), PINNED.parent))
    for link in robot.findall('link'):
        for element in (*link.findall('visual'), *link.findall('collision')):
            link.remove(element)
    ET.SubElement(ET.SubElement(robot, 'mujoco'), 'compiler', strippath='false', fusestatic='false', balanceinertia='false')
    models = mujoco.MjModel.from_xml_path(str(PINNED)), mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))
    names = [{m.body(i).name.replace('/', '_'): i for i in range(m.nbody)} for m in models]
    shared = [n for n in names[0] if n in names[1] and n not in ('world',) and models[0].body_mass[names[0][n]] > 0]
    assert len(shared) == 16
    for name in shared:
        a, b = names[0][name], names[1][name]
        assert models[1].body_mass[b] == pytest.approx(models[0].body_mass[a], rel=1e-4)
        assert models[1].body_inertia[b] == pytest.approx(models[0].body_inertia[a], rel=2e-3)
    poses = []
    for m, ids, separator in zip(models, names, '/_'):
        data = mujoco.MjData(m)
        for name, value in bench.GRASP.items():
            data.qpos[m.joint(name.replace('_', separator)).qposadr[0]] = value
        mujoco.mj_forward(m, data)
        rotation = data.xmat[ids[bench.BASE]].reshape(3, 3)
        poses.append({n: (data.xipos[ids[n]]-data.xpos[ids[bench.BASE]]) @ rotation for n in shared})
    for name in shared:
        assert np.allclose(poses[0][name], poses[1][name], atol=1e-5), name
