"""The temporary Gazebo world copy keeps relative meshes and actor skins resolvable (R6.8)."""
import importlib.util
from pathlib import Path


def load_launch():
    path = Path(__file__).resolve().parents[2] / 'robot_lab_description' / 'launch' / 'gazebo.launch.py'
    spec = importlib.util.spec_from_file_location('robot_lab_gazebo_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_relative_uris_and_actor_filenames_become_absolute(tmp_path):
    world = tmp_path / 'city.world'
    world.write_text('<sdf version="1.9"><world name="city">'
                     '<model name="b"><link name="l"><visual name="v"><geometry><mesh><uri>buildings/b1.obj</uri>'
                     '</mesh></geometry></visual></link></model>'
                     '<actor name="car"><skin><filename>vehicle_box.dae</filename></skin>'
                     '<animation name="walk"><filename>package://robot_lab_description/meshes/walk.dae</filename></animation>'
                     '</actor></world></sdf>')
    text = Path(load_launch().world_with_contact_system(str(world))).read_text()
    assert '<uri>%s</uri>' % (tmp_path / 'buildings/b1.obj') in text
    assert '<filename>%s</filename>' % (tmp_path / 'vehicle_box.dae') in text
    assert '<filename>package://robot_lab_description/meshes/walk.dae</filename>' in text   # URIs stay


def _fake_seed_library(tmp_path, monkeypatch):
    import ament_index_python.packages as packages
    (tmp_path / 'prefix/lib').mkdir(parents=True)
    (tmp_path / 'prefix/lib/librobot_lab_simulation_seed.so').write_text('')
    monkeypatch.setattr(packages, 'get_package_prefix', lambda name: str(tmp_path / 'prefix'))


def test_seed_system_is_added_once_and_keeps_declared_systems(tmp_path, monkeypatch):
    """R7: sim_seed adds the seed system; worlds without systems also get Gazebo's defaults."""
    import pytest
    _fake_seed_library(tmp_path, monkeypatch)
    launch = load_launch()
    bare = tmp_path / 'bare.world'
    bare.write_text('<sdf version="1.9"><world name="w"><model name="m"><plugin filename="x" name="y"/></model>'
                    '</world></sdf>')
    text = Path(launch.world_with_seed(str(bare), 42)).read_text()
    assert text.count('robot_lab::SimulationSeed') == 1 and '<seed>42</seed>' in text
    assert 'ignition::gazebo::systems::Physics' in text          # model plugins do not count as world systems
    declared = tmp_path / 'declared.world'
    declared.write_text('<sdf version="1.9"><world name="w"><plugin filename="p" name="ignition::gazebo::systems::Physics"/>'
                        '</world></sdf>')
    text = Path(launch.world_with_seed(str(declared), 7)).read_text()
    assert text.count('ignition::gazebo::systems::Physics') == 1 and '<seed>7</seed>' in text
    with pytest.raises(ValueError):
        launch.world_with_seed(str(declared), 2 ** 32)


def test_seed_copy_replaces_old_seed_before_sensors_and_preserves_asset_schemes(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET
    _fake_seed_library(tmp_path, monkeypatch)
    world=tmp_path/'assets.world'
    original='''<sdf version="1.9"><world name="w">
      <plugin filename="sensors" name="ignition::gazebo::systems::Sensors"/>
      <plugin filename="old" name="robot_lab::SimulationSeed"><seed>9</seed></plugin>
      <model name="assets"><link name="l">
        <visual name="relative"><geometry><mesh><uri> meshes/a.obj </uri></mesh></geometry></visual>
        <visual name="package"><geometry><mesh><uri> package://demo/a.obj </uri></mesh></geometry></visual>
        <visual name="web"><geometry><mesh><uri> https://example.org/a.obj </uri></mesh></geometry></visual>
      </link></model></world></sdf>'''
    world.write_text(original)
    launch=load_launch()
    copy=Path(launch.world_with_seed(str(world),42))
    root=ET.parse(copy).getroot();plugins=root.find('world').findall('plugin')
    assert [p.get('name') for p in plugins]==['robot_lab::SimulationSeed','ignition::gazebo::systems::Sensors']
    assert plugins[0].findtext('seed')=='42'
    assert [e.text.strip() for e in root.iter('uri')]==[
        str(tmp_path/'meshes/a.obj'),'package://demo/a.obj','https://example.org/a.obj']
    assert world.read_text()==original and copy!=world
    assert launch.world_with_seed(str(world),42)==str(copy)


def test_scripted_actors_get_one_moving_collider_each(tmp_path, monkeypatch):
    """R6.2: waypoint-scripted actors get a collider shaped like their skin; Classic scripts do not."""
    import xml.etree.ElementTree as ET
    import ament_index_python.packages as packages
    (tmp_path / 'prefix/lib').mkdir(parents=True)
    (tmp_path / 'prefix/lib/librobot_lab_actor_colliders.so').write_text('')
    monkeypatch.setattr(packages, 'get_package_prefix', lambda name: str(tmp_path / 'prefix'))
    script = '<script><loop>true</loop><trajectory id="0" type="walk"><waypoint><time>0</time><pose>0 0 1 0 0 0</pose>' \
             '</waypoint><waypoint><time>4</time><pose>4 0 1 0 0 0</pose></waypoint></trajectory></script>'
    world = tmp_path / 'street.world'
    world.write_text('<sdf version="1.9"><world name="w">'
                     '<actor name="person_00"><pose>1 2 0 0 0 0</pose><skin><filename>walk.dae</filename></skin>%s</actor>'
                     '<actor name="vehicle_00"><skin><filename>vehicle_box.dae</filename></skin>%s</actor>'
                     '<actor name="old_box"><animation name="move"><script><trajectory><control/></trajectory></script>'
                     '</animation></actor></world></sdf>' % (script, script))
    out, added = load_launch().world_with_actor_colliders(str(world))
    assert added == ['person_00', 'vehicle_00']
    root = ET.parse(out).getroot().find('world')
    person = root.find("model[@name='person_00__collider']")
    assert person.findtext('pose') == '1 2 0.85 0 0 0' and person.find('.//cylinder') is not None
    assert root.find("model[@name='vehicle_00__collider']//box/size").text == '4.4 1.8 1.5'
    assert root.find("model[@name='old_box__collider']") is None
    assert [p.get('name') for p in root.findall('plugin')].count('robot_lab::ActorColliders') == 1
    assert 'ignition::gazebo::systems::Physics' in [p.get('name') for p in root.findall('plugin')]
    plain = tmp_path / 'plain.world'
    plain.write_text('<sdf version="1.9"><world name="w"/></sdf>')
    assert load_launch().world_with_actor_colliders(str(plain)) == (str(plain), [])


def test_force_pulse_world_names_the_model_and_keeps_the_default_systems(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET
    import ament_index_python.packages as packages
    import pytest
    (tmp_path / 'prefix/lib').mkdir(parents=True)
    (tmp_path / 'prefix/lib/librobot_lab_force_pulse.so').touch()
    monkeypatch.setattr(packages, 'get_package_prefix', lambda _name: str(tmp_path / 'prefix'))
    world = tmp_path / 'plain.world'
    world.write_text('<sdf version="1.9"><world name="plain"/></sdf>')
    push = load_launch().world_with_force_pulse
    plugins = ET.parse(push(str(world), 'go2', 600., 10., .2, 1)).getroot().findall('world/plugin')
    assert [p.get('name') for p in plugins][-1] == 'robot_lab::ForcePulse' and len(plugins) == 4
    assert {c.tag: c.text for c in plugins[-1]} == dict(model='go2', force='0 600 0', start='10', duration='0.2')
    with pytest.raises(ValueError, match='perturbation_axis'):
        push(str(world), 'go2', 600., 10., .2, 3)


def test_go2_imu_reports_world_attitude():
    """Fortress otherwise reports it relative to the spawn attitude: a Go2 spawned on its back read level."""
    import xml.etree.ElementTree as ET
    path = Path(__file__).resolve().parents[2] / 'robot_lab_robots/unitree/go2_description/xacro/go2_ros2_control.xacro'
    imus = [sensor for sensor in ET.parse(path).iter('sensor') if sensor.get('type') == 'imu']
    assert imus
    for sensor in imus:
        assert sensor.findtext('imu/orientation_reference_frame/localization') == 'ENU'


def test_gazebo_unpause_is_repeated_when_a_step_batch_pauses_the_world_again():
    path = (Path(__file__).resolve().parents[2] / 'robot_lab_description/scripts/gazebo_unpause_when_ready.py')
    spec = importlib.util.spec_from_file_location('gazebo_unpause_when_ready', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    requests, seen = [], iter([4, 10, 260])   # still stepping; paused at the 10 requested; running

    def control(world, request):
        requests.append((world, request))
    assert module.unpause('w', 10, control, lambda world: next(seen), wait_s=0.) == (True, 3)
    assert requests == [('w', 'pause: false')] * 3
    assert module.unpause('w', 10, control, lambda world: 10, tries=2, wait_s=0.) == (False, 2)


def test_wheel_slip_is_in_the_spawned_model_without_display_plugins(tmp_path):
    """V13: navigation launches spawn without the display plugins and still need the slip."""
    from launch import LaunchContext
    from launch.actions import OpaqueFunction
    from launch_ros.utilities import evaluate_parameters
    urdf = tmp_path / 'cart.urdf'
    urdf.write_text('<robot name="cart"><link name="base"/><link name="wheel"><collision><geometry>'
                    '<cylinder radius="0.1" length="0.05"/></geometry></collision></link>'
                    '<joint name="wheel_joint" type="continuous"><parent link="base"/><child link="wheel"/>'
                    '<axis xyz="0 1 0"/></joint></robot>')
    publisher = next(action for action in load_launch().generate_launch_description().entities
                     if isinstance(action, OpaqueFunction)
                     and action._OpaqueFunction__function.__name__ == 'make_robot_state_publisher')
    for slip, expected in (('', False), ('{"joints": ["wheel_joint"], "slip": 0.001}', True)):
        context = LaunchContext()
        context.launch_configurations.update(
            spawn_robot='true', model=str(urdf), robot_name='cart', sensor_faults='', display_plugins='false',
            wheel_slip=slip, use_sim_time='true')
        node, = publisher.execute(context)
        text = evaluate_parameters(context, node._Node__parameters)[0]['robot_description']
        assert ('slip2' in text) is expected, slip
