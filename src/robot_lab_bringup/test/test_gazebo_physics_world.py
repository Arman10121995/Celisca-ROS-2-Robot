"""World-step preparation must retain geometry, identity and local resources."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.gazebo_physics_world import (
    COMPLIANT_STEP_BOUNDS,
    bounded_world_for_robot,
    cap_physics_step,
    stage_mesh_collisions,
    stage_workcell_camera,
)


def test_workcell_camera_renders_optical_axis_and_preserves_collision_geometry(tmp_path):
    from scipy.spatial.transform import Rotation
    from robot_lab_utils.camera_model import WORKCELL_RGBD_FRAME

    source = tmp_path / 'fixture.world'
    source.write_text('''<sdf version="1.7"><world name="fixture">
      <plugin name="ignition::gazebo::systems::Physics" filename="ignition-gazebo-physics-system"/>
      <model name="pickup_stepped_mesh"><link name="link">
        <collision name="foot"><geometry><mesh><uri>file:///foot.stl</uri></mesh></geometry></collision>
        <visual name="foot"><material><diffuse>.24 .48 .78 1</diffuse></material></visual>
      </link></model></world></sdf>''')
    pose = [.5, -.25, .95, 0., 1., 0., 0.]
    result = Path(stage_workcell_camera(source, pose, tmp_path))
    world = ET.parse(result).find('world')
    assert [p.get('name').split('::')[-1] for p in world.findall('plugin')] == ['Physics', 'Sensors']
    assert ET.tostring(world.find('.//collision')) == ET.tostring(ET.parse(source).find('.//collision'))
    assert world.findtext('.//visual/material/ambient') == '0.85 0.2 0.15 1'
    assert not ET.parse(source).findall('.//sensor')
    camera = world.find("model[@name='robot_lab_workcell_camera']")
    assert camera.findtext('link/sensor/camera/optical_frame_id') == WORKCELL_RGBD_FRAME
    values = list(map(float, camera.findtext('pose').split()))
    assert values[:3] == pose[:3]
    mount = Rotation.from_euler('xyz', values[3:])
    assert mount.apply([1., 0., 0.]) == pytest.approx([0., 0., -1.])
    assert mount.apply([0., 0., 1.]) == pytest.approx([0., 1., 0.])
    with pytest.raises(ValueError, match='unit WXYZ'):
        stage_workcell_camera(source, [0.] * 7, tmp_path)


def test_compliant_robot_cap_preserves_selected_geometry_and_resource_closure(tmp_path):
    source = tmp_path/'original'; source.mkdir()
    (source/'terrain.png').write_bytes(b'Fixture resource, not generated robot metrics')
    world = source/'selected.world'
    world.write_text('''<sdf version="1.7"><world name="selected">
      <physics type="ode"><max_step_size>.01</max_step_size></physics>
      <model name="actual_floor"><static>true</static><link name="floor">
        <collision name="terrain"><geometry><heightmap><uri>terrain.png</uri>
        <size>12 10 2</size></heightmap></geometry></collision></link></model>
      <plugin filename="actor_system" name="selected_plugin"/></world></sdf>''')
    original = world.read_bytes()
    target = Path(cap_physics_step(world, .002, tmp_path/'runtime'))
    root = ET.parse(target).getroot()
    assert world.read_bytes() == original
    assert root.find('world').get('name') == 'selected'
    assert root.find('world/model').get('name') == 'actual_floor'
    assert root.find('.//heightmap/size').text == '12 10 2'
    assert root.find('.//heightmap/uri').text == (source/'terrain.png').as_uri()
    assert root.find('world/plugin').get('filename') == 'actor_system'
    assert root.find('world/physics/max_step_size').text == '0.002'
    assert cap_physics_step(world, .002, tmp_path/'runtime') == str(target)


@pytest.mark.parametrize('variant', ['mesh', 'arch'])
def test_fortress_staging_adds_normals_to_the_original_collision_triangles(tmp_path, variant):
    import struct
    from urllib.parse import unquote, urlparse

    import numpy as np
    from robot_lab_utils.mesh_assets import _load_indexed_mesh, _read_binary_stl

    pytest.importorskip('trimesh')
    name = f'arm_pick_place_compound_{variant}'
    source = Path(__file__).resolve().parents[2] / 'robot_lab_maps' / 'maps' / name / 'worlds' / f'{name}.world'
    original = ET.parse(source).find('.//collision/geometry/mesh/uri').text
    staged = Path(stage_mesh_collisions(source, tmp_path))
    root = ET.parse(staged)
    collision = Path(unquote(urlparse(root.findtext('.//collision/geometry/mesh/uri')).path))
    assert root.findtext('.//visual/geometry/mesh/uri') == (source.parent / original).as_uri()
    vertices, faces = _load_indexed_mesh(source.parent / original)
    actual_vertices, actual_faces = _read_binary_stl(collision)
    assert np.asarray(actual_vertices)[np.asarray(actual_faces)] == pytest.approx(vertices[faces], abs=1e-8)
    with collision.open('rb') as binary:
        binary.seek(84)
        assert np.linalg.norm(struct.unpack('<3f', binary.read(12))) == pytest.approx(1.)
    assert stage_mesh_collisions(source, tmp_path) == str(staged)


def test_git_lfs_pointer_is_named_instead_of_read_as_a_mesh(tmp_path):
    from robot_lab_utils.mesh_assets import _load_indexed_mesh
    pointer = tmp_path / 'wall.stl'
    pointer.write_text('version https://git-lfs.github.com/spec/v1\noid sha256:' + 64 * '0' + '\nsize 684\n')
    with pytest.raises(ValueError, match='git lfs pull'):
        _load_indexed_mesh(pointer)


def _face_check():
    import importlib.util

    tool = Path(__file__).resolve().parents[2] / 'robot_lab_maps/tools/check_wall_faces.py'
    spec = importlib.util.spec_from_file_location('check_wall_faces', tool)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.integration
def test_two_sided_staging_turns_a_wall_face_to_every_free_cell(tmp_path):
    faces = _face_check()
    name = 'celisca_floor_1_furniture'
    source = faces.MAPS / name / 'worlds' / f'{name}.world'
    before = faces.check(name, cells=40)
    staged = Path(stage_mesh_collisions(source, tmp_path, two_sided=True))
    after = faces.check(name, staged, cells=40)
    assert min(row['back_share'] for row in before['heights']) > .5
    assert [row['back'] for row in after['heights']] == [0, 0, 0]
    assert all(row['front'] == old['front'] + old['back']
               for row, old in zip(after['heights'], before['heights']))
    original, doubled = ET.parse(source), ET.parse(staged)
    assert doubled.findtext('.//collision/geometry/mesh/scale') == original.findtext(
        './/collision/geometry/mesh/scale')
    assert [ET.tostring(v) for v in doubled.iter('visual')] == [ET.tostring(v) for v in original.iter('visual')]
    assert stage_mesh_collisions(source, tmp_path, two_sided=True) == str(staged)
    assert stage_mesh_collisions(source, tmp_path) == str(source.resolve())


def test_every_mesh_world_with_walls_is_staged_two_sided():
    import yaml

    config = Path(__file__).resolve().parents[1] / 'config/sim_maps.yaml'
    maps = yaml.safe_load(config.read_text())['maps']
    faces = _face_check()
    for name, profile in maps.items():
        gazebo = profile.get('gazebo') or {}
        world = faces.MAPS.parent / str(gazebo.get('world_path', ''))
        if gazebo.get('world_package') != 'robot_lab_maps' or not world.is_file():
            continue
        static = [m for m in ET.parse(world).getroot().iter('model')
                  if (m.findtext('static') or '').strip() in ('true', '1')
                  and m.find('.//collision/geometry/mesh') is not None]
        assert not static or gazebo.get('two_sided_collisions') is True, name


def test_every_mesh_model_of_a_world_is_solid():
    """A mesh that is only drawn is a wall in MuJoCo, PyBullet and Isaac, and air in Gazebo and for the planner."""
    for world in sorted((Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps').glob('*/worlds/*.world')):
        drawn_only = [m.get('name') for m in ET.parse(world).getroot().iter('model')
                      if m.find('.//visual/geometry/mesh') is not None and m.find('.//collision') is None]
        assert not drawn_only, f'{world.name}: {drawn_only}'


@pytest.mark.parametrize('step', [.001, .002, None])
def test_smaller_or_default_world_step_is_not_increased(tmp_path, step):
    physics = '' if step is None else f'<physics><max_step_size>{step}</max_step_size></physics>'
    world = tmp_path/'world.sdf'; world.write_text(f'<sdf><world name="kept">{physics}</world></sdf>')
    assert cap_physics_step(world, .002, tmp_path/'runtime') == str(world)
    assert not (tmp_path/'runtime').exists()


@pytest.mark.parametrize('step', [0, -.001, float('nan'), float('inf'), .1])
def test_invalid_step_rejected(tmp_path, step):
    world = tmp_path/'world.sdf'; world.write_text('<sdf><world name="kept"/></sdf>')
    with pytest.raises(ValueError, match='maximum step'):
        cap_physics_step(world, step, tmp_path/'runtime')


def _coarse_world(tmp_path):
    world = tmp_path/'selected.world'
    world.write_text('<sdf version="1.7"><world name="selected">'
                     '<physics type="ode"><max_step_size>0.01</max_step_size></physics>'
                     '<model name="floor"><static>true</static></model></world></sdf>')
    return world


def test_bounded_robot_caps_only_the_gazebo_path(tmp_path):
    world = _coarse_world(tmp_path)
    profile = dict(name='compliant_base', gazebo_max_physics_step_s=.002)
    target = Path(bounded_world_for_robot(world, profile, 'gazebo', tmp_path/'runtime'))
    assert target != world.resolve()
    assert world.read_text().count('0.01') == 1
    assert ET.parse(target).find('world/physics/max_step_size').text == '0.002'
    # The same selection on another backend keeps the exact selected world.
    assert bounded_world_for_robot(world, profile, 'mujoco', tmp_path/'runtime') == str(world)


def test_robot_without_a_bound_launches_the_selected_world(tmp_path):
    world = _coarse_world(tmp_path)
    assert bounded_world_for_robot(world, dict(name='plain'), 'gazebo',
                                   tmp_path/'runtime') == str(world)
    assert bounded_world_for_robot(world, None, 'gazebo',
                                   tmp_path/'runtime') == str(world)
    assert not (tmp_path/'runtime').exists()


def test_world_already_inside_the_bound_is_not_rewritten(tmp_path):
    world = tmp_path/'fine.world'
    world.write_text('<sdf><world name="fine">'
                     '<physics><max_step_size>0.002</max_step_size></physics></world></sdf>')
    profile = dict(name='compliant_base', gazebo_max_physics_step_s=.002)
    assert bounded_world_for_robot(world, profile, 'gazebo', tmp_path/'runtime') == str(world)
    assert not (tmp_path/'runtime').exists()


def test_turtlebot4_profiles_carry_the_measured_step_bound():
    """Both installed TurtleBot4 profiles must keep the measured 2 ms bound."""
    assert COMPLIANT_STEP_BOUNDS == {
        'asset_turtlebot4_standard': .002,
        'asset_turtlebot4_lite': .002,
    }


def test_launch_and_provisioner_are_wired_to_the_bound():
    """The bound must reach the launch (via the profile) and the profile must
    come from the provisioner, not from a hand-edited catalog."""
    bringup = Path(__file__).resolve().parents[1]
    launch = (bringup/'launch'/'simulated_robot.launch.py').read_text()
    assert 'bounded_world_for_robot' in launch
    provisioner = (bringup.parents[1]/'scripts'/'provision_extension_assets.py').read_text()
    assert 'COMPLIANT_STEP_BOUNDS' in provisioner
    assert "profile['gazebo_max_physics_step_s']" in provisioner


def test_track_physics_engine_requires_a_matching_receipt(tmp_path):
    import hashlib
    import json
    from robot_lab_utils.gazebo_physics_world import track_physics_engine
    assert track_physics_engine(tmp_path) is None                     # not provisioned
    plugin = tmp_path / 'libdart.so'
    plugin.write_bytes(b'plugin')
    receipt = tmp_path / 'native_tracks' / 'receipt.json'
    receipt.parent.mkdir()
    receipt.write_text(json.dumps(dict(engine=str(plugin), engine_sha256=hashlib.sha256(b'plugin').hexdigest(),
                                       library_paths=[str(tmp_path)])))
    assert track_physics_engine(tmp_path)['engine'] == str(plugin)
    plugin.write_bytes(b'changed')                                    # differs from its build receipt
    assert track_physics_engine(tmp_path) is None


def test_wall_bases_require_paired_upright_floor_facets():
    import numpy as np
    from robot_lab_utils.gazebo_physics_world import _wall_bases

    vertices = np.asarray([[0., 0., 0.], [1., 0., .01], [0., 0., 2.], [1., .003, 2.]])
    faces = np.array([[0, 1, 2], [1, 2, 3]])
    assert not list(_wall_bases(vertices, faces[:1]))
    assert not list(_wall_bases(vertices + [0., 0., .3], faces))
    (mid, length, yaw), = _wall_bases(vertices, np.vstack([faces, faces[:, ::-1]]))
    assert mid.tolist() == [.5, 0.] and length == 1. and yaw == 0.
    vertices[3, 1] = .25
    assert not list(_wall_bases(vertices, faces))


@pytest.mark.integration
def test_vacuum_wall_bases_cover_the_furnished_room_without_editing_the_original(tmp_path):
    name = 'celisca_floor_1_furniture'
    source = _face_check().MAPS / name / 'worlds' / f'{name}.world'
    original = source.read_bytes()
    plain = stage_mesh_collisions(source, tmp_path, two_sided=True)
    guarded = stage_mesh_collisions(source, tmp_path, two_sided=True, wall_bases=True)
    assert source.read_bytes() == original and guarded != plain

    def guards(path):
        return [c for c in ET.parse(path).iter('collision') if '_wall_base_' in c.get('name', '')]

    assert not guards(plain)
    boxes = guards(guarded)
    poses = [list(map(float, c.findtext('pose').split())) for c in boxes]
    assert any(-6.40 < x < -6.26 and abs(y - 5.885) < .005 for x, y, *_ in poses)
    assert all(list(map(float, c.findtext('geometry/box/size').split()))[1:] == [.006, .15] for c in boxes)
    assert stage_mesh_collisions(source, tmp_path, two_sided=True, wall_bases=True) == guarded


def test_mesh_step_is_opt_in_cached_and_respects_authored_physics(tmp_path):
    obj = tmp_path / 'wall.obj'
    obj.write_text('v 0 0 0\nv 0 1 0\nv 0 0 2\nf 1 2 3\n')
    world = tmp_path / 'test.world'
    sdf = ('<sdf><world name="test"><model name="wall"><link name="body">'
           '<collision name="wall"><geometry><mesh><uri>wall.obj</uri></mesh></geometry>'
           '</collision></link></model></world></sdf>')
    world.write_text(sdf)
    plain = stage_mesh_collisions(world, tmp_path)
    fast = stage_mesh_collisions(world, tmp_path, default_step_s=.005)
    assert fast != plain and world.read_text() == sdf
    assert ET.parse(plain).find('world/physics') is None
    assert ET.parse(fast).findtext('world/physics/max_step_size') == '0.005'
    assert fast == stage_mesh_collisions(world, tmp_path, default_step_s=.005)
    for step in (0., -.001, .01, float('nan')):
        with pytest.raises(ValueError):
            stage_mesh_collisions(world, tmp_path, default_step_s=step)
    world.write_text(sdf.replace('</world>', '<physics><max_step_size>0.002</max_step_size></physics></world>'))
    authored = stage_mesh_collisions(world, tmp_path, default_step_s=.005)
    assert ET.parse(authored).findtext('world/physics/max_step_size') == '0.002'
