"""Cap a compliant robot's physics step without replacing its selected world."""
import hashlib
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET


# Robots whose compliant/suspended contacts were measured diverging from
# ground truth in the coarse worlds declare the finest Gazebo integration
# step they need. 2026-10-06: the TurtleBot4's original Create3 suspension
# and casters integrated 3.18 m of phantom wheel odometry against 1.15 m of
# real travel inside 16 s in the stock 10 ms nav_obstacle world (Nav2
# aborted); the same selected world capped to 2 ms passed the identical
# route at 0.084 m truth error. Worlds already at or below the bound
# (nav_empty is 2 ms) launch unchanged.
COMPLIANT_STEP_BOUNDS = {
    "asset_turtlebot4_standard": .002,
    "asset_turtlebot4_lite": .002,
}


def bounded_world_for_robot(world_file, robot_profile, simulator, runtime_root=None):
    """World path to launch for this robot/backend selection.

    Returns the selected world unchanged unless the robot declares a
    ``gazebo_max_physics_step_s`` bound *and* Gazebo is the selected
    backend; a coarser world then launches as a cached derivative with the
    bound applied (see ``cap_physics_step``).
    """
    if simulator != "gazebo":
        return str(world_file)
    bound = (robot_profile or {}).get("gazebo_max_physics_step_s")
    if not bound:
        return str(world_file)
    target = cap_physics_step(world_file, bound, runtime_root=runtime_root)
    if target != str(Path(world_file).resolve()):
        print("[robot_lab] %s needs a bounded Gazebo physics step: launching "
              "cached derivative %s (source world unchanged)"
              % ((robot_profile or {}).get("name", "robot"), target))
    return target


def cap_physics_step(world_file, maximum_step, runtime_root=None):
    source = Path(world_file).resolve()
    maximum = float(maximum_step)
    if not math.isfinite(maximum) or not 0 < maximum <= .02:
        raise ValueError('Gazebo physics maximum step must be finite and within (0, 0.02] seconds')
    data = source.read_bytes()
    root = ET.fromstring(data)
    worlds = root.findall('world')
    if len(worlds) != 1:
        raise ValueError('Physics preparation requires one selected SDF world')
    world = worlds[0]
    profiles = world.findall('physics')
    physics = next((p for p in profiles if p.get('default', '').lower() in ('true', '1')),
                   profiles[0] if profiles else None)
    step = physics.find('max_step_size') if physics is not None else None
    # SDF's default is 1 ms, which already meets this controller's bound.
    original = float(step.text) if step is not None else .001
    if not math.isfinite(original) or original <= 0:
        raise ValueError('Selected world physics step must be finite and positive')
    if original <= maximum:
        return str(source)
    if physics is None:
        physics = ET.SubElement(world, 'physics', name='robot_lab_physics', type='ode')
    if step is None:
        step = ET.SubElement(physics, 'max_step_size')
    step.text = format(maximum, '.12g')
    # A cached derivative lives away from the source. Preserve local mesh,
    # include, heightmap and texture resources through absolute file URIs.
    resources = []
    for element in world.iter():
        if element.tag not in ('uri', 'image', 'diffuse', 'normal', 'albedo_map', 'normal_map'):
            continue
        text = (element.text or '').strip()
        if not text or '://' in text or Path(text).is_absolute():
            continue
        local = source.parent/text
        if local.exists():
            element.text = local.resolve().as_uri()
            resources.append(dict(original=text, resolved=element.text))
    payload = ET.tostring(root, encoding='utf-8', xml_declaration=True)
    identity = hashlib.sha256(data+str(source).encode()+payload).hexdigest()[:20]
    base = Path(runtime_root or os.environ.get('ROBOT_LAB_RUNTIME_ROOT',
                '/workspace/molar/robot_lab_runtime'))/'gazebo_worlds'
    folder = base/(source.stem+'-'+identity)
    folder.mkdir(parents=True, exist_ok=True)
    target = folder/source.name
    if not target.is_file() or target.read_bytes() != payload:
        temporary = folder/(source.name+'.partial')
        temporary.write_bytes(payload)
        temporary.replace(target)
    (folder/'manifest.json').write_text(json.dumps(dict(source=str(source),
        source_sha256=hashlib.sha256(data).hexdigest(), world_name=world.get('name'),
        source_max_step_s=original, effective_max_step_s=maximum,
        output_sha256=hashlib.sha256(payload).hexdigest(), resources=resources,
        scope='Same selected world geometry/plugins; smaller physics integration step'), indent=2)+'\n')
    return str(target)


def _collision_mesh_file(value, folder):
    if value.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        package, _, relative = value[len('package://'):].partition('/')
        return Path(get_package_share_directory(package), relative).resolve(strict=True)
    if value.startswith('file://'):
        return Path(unquote(urlparse(value).path)).resolve(strict=True)
    return (folder / value).resolve(strict=True)


def _wall_bases(vertices, faces):
    """Foot edges of near-vertical, floor-to-wall quad pairs, in scaled metres.

    Require a shared diagonal and two vertical sides. A single sloped
    triangle or a lintel above a doorway must not fill a walkable opening.
    """
    import numpy as np

    low_edges, high_edges = {}, {}
    for face in faces:
        low = [i for i in face if -.02 <= vertices[i, 2] <= .025]
        high = [i for i in face if vertices[i, 2] >= 1.8]
        if len(low) + len(high) != 3 or not low or not high:
            continue
        for bottom in low:
            for top in high:
                if np.linalg.norm(vertices[top, :2] - vertices[bottom, :2]) > .012:
                    continue
                if len(low) == 2:
                    other = next(i for i in low if i != bottom)
                    low_edges[(other, top)] = bottom
                else:
                    other = next(i for i in high if i != top)
                    high_edges[(bottom, other)] = top
    emitted = set()
    for diagonal, bottom in low_edges.items():
        if diagonal not in high_edges:
            continue
        edge = tuple(sorted((bottom, diagonal[0])))
        if edge in emitted:
            continue
        emitted.add(edge)
        a, b = vertices[list(edge), :2]
        length = math.dist(a, b)
        if length >= .025:
            yield (a + b) / 2., length, math.atan2(b[1] - a[1], b[0] - a[0])


def _add_wall_bases(root, uri, vertices, faces):
    """Support small cylindrical bodies at floor level on the original wall lines."""
    import numpy as np

    for model in root.iter('model'):
        if model.findtext('static', '').strip().lower() not in ('true', '1'):
            continue
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                mesh = collision.find('geometry/mesh')
                if mesh is None or mesh.find('uri') is not uri:
                    continue
                if collision.find('pose') is not None:
                    raise ValueError('Wall bases require a link-aligned collision mesh')
                scale = [float(v) for v in mesh.findtext('scale', '1 1 1').split()]
                if len(scale) != 3 or not all(math.isfinite(v) and v > 0. for v in scale):
                    raise ValueError('Invalid collision mesh scale for wall bases')
                points = np.asarray(vertices, dtype=float) * scale
                for index, (mid, length, yaw) in enumerate(_wall_bases(points, faces)):
                    name = f"{collision.get('name')}_wall_base_{index}"
                    box = ET.SubElement(link, 'collision', name=name)
                    ET.SubElement(box, 'pose').text = f'{mid[0]} {mid[1]} .075 0 0 {yaw}'
                    shape = ET.SubElement(ET.SubElement(box, 'geometry'), 'box')
                    ET.SubElement(shape, 'size').text = f'{length} .006 .15'
                return


def stage_mesh_collisions(world_file, runtime_root=None, two_sided=False, wall_bases=False,
                          default_step_s=None):
    """Give Fortress DART collision meshes facet normals without changing their triangles.

    ODE's cylinder and sphere tests skip a triangle whose normal points away
    from the body, so a round robot drives into a wall wound the wrong way
    round. ``two_sided`` stages every collision mesh with each triangle in
    both windings. Optional wall bases add narrow box contacts for low robots.
    """
    import numpy as np

    from .mesh_assets import _load_indexed_mesh, _write_binary_stl

    source = Path(world_file).resolve(strict=True)
    data = source.read_bytes()
    root = ET.fromstring(data)
    meshes = {}
    for uri in root.findall('.//collision/geometry/mesh/uri'):
        value = (uri.text or '').strip()
        if two_sided or wall_bases or '://' not in value and Path(value).suffix.lower() == '.obj':
            meshes.setdefault(_collision_mesh_file(value, source.parent), []).append(uri)
    if not meshes:
        return str(source)

    digest = hashlib.sha256(data + str(source).encode())
    # Only opt-in map/robot pairs can override the implicit 1 ms SDF default.
    # Preserve authored physics profiles, including ones with no explicit step.
    if default_step_s is not None:
        step = float(default_step_s)
        if not math.isfinite(step) or not 0 < step <= .005:
            raise ValueError('Mesh world step must be within (0, 0.005] seconds')
        worlds = root.findall('world')
        if len(worlds) != 1:
            raise ValueError('Mesh world step requires one SDF world')
        if worlds[0].find('physics') is None:
            physics = ET.SubElement(worlds[0], 'physics', name='robot_lab_mesh', type='ode')
            ET.SubElement(physics, 'max_step_size').text = format(step, '.12g')
            digest.update(b'default-step:' + ET.tostring(physics))
    for path in meshes:
        digest.update(path.read_bytes())
    if two_sided:
        digest.update(b'two-sided')
    if wall_bases:
        digest.update(b'wall-bases-6mm-v1')
    root_dir = Path(runtime_root or os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
    output = root_dir / 'gazebo_mesh_collisions' / digest.hexdigest()[:20]
    output.mkdir(parents=True, exist_ok=True)
    target = output / source.name
    if target.is_file():
        return str(target)

    with TemporaryDirectory(dir=output) as scratch:
        staging = Path(scratch)
        for index, (path, elements) in enumerate(meshes.items()):
            name = f'{index}-{path.stem}.stl'
            vertices, faces = _load_indexed_mesh(path)
            if wall_bases:
                for uri in elements:
                    _add_wall_bases(root, uri, vertices, faces)
            if two_sided:
                faces = np.concatenate((faces, faces[:, ::-1]))
            _write_binary_stl(staging / name, vertices, faces)
            (staging / name).replace(output / name)
            for uri in elements:
                uri.text = (output / name).resolve().as_uri()
        for uri in root.iter('uri'):
            value = (uri.text or '').strip()
            local = source.parent / value
            if value and '://' not in value and local.is_file():
                uri.text = local.resolve().as_uri()
        candidate = staging / source.name
        ET.ElementTree(root).write(candidate, encoding='utf-8', xml_declaration=True)
        candidate.replace(target)
    return str(target)


def add_workcell_sensor(world, optical_pose):
    """Mount a calibrated RGB-D fixture in a world with a Sensors system."""
    import warnings
    import numpy as np
    from scipy.spatial.transform import Rotation
    from .camera_model import OAKD, WORKCELL_RGBD_FRAME

    pose = np.asarray(optical_pose, dtype=float)
    if pose.shape != (7,) or not np.isfinite(pose).all() or not np.isclose(np.linalg.norm(pose[3:]), 1.):
        raise ValueError('Workcell camera needs an XYZ position and a unit WXYZ optical quaternion')
    # Gazebo renders along link X with Z up. Optical +Z is forward, -Y is up.
    optical = Rotation.from_quat(np.roll(pose[3:], -1))
    mount = optical * Rotation.from_matrix([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    with warnings.catch_warnings():
        # Straight down has equivalent RPY triples. SciPy fixes yaw to zero.
        warnings.filterwarnings('ignore', message='Gimbal lock detected')
        angles = mount.as_euler('xyz')
    model = ET.SubElement(world, 'model', name='robot_lab_workcell_camera')
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, (*pose[:3], *angles)))
    link = ET.SubElement(model, 'link', name='mount')
    sensor = ET.SubElement(link, 'sensor', type='rgbd_camera', name='rgbd_camera')
    ET.SubElement(sensor, 'topic').text = '/robot_lab/workcell'
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '5'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'optical_frame_id').text = WORKCELL_RGBD_FRAME
    ET.SubElement(camera, 'horizontal_fov').text = str(OAKD['horizontal_fov'])
    for group, fields in [('image', ('width', 'height')), ('clip', ('near', 'far'))]:
        element = ET.SubElement(camera, group)
        for field in fields:
            ET.SubElement(element, field).text = str(OAKD[field])


def stage_workcell_camera(world_file, optical_pose, runtime_root=None):
    """Add the overhead RGB-D fixture after loading Fortress's default systems."""
    root = ET.parse(world_file).getroot()
    world = root.find('world')
    if world is None or not world.findall('plugin'):
        raise ValueError('Prepare the world systems before adding the workcell sensor')
    if not any(p.get('name', '').endswith('::Sensors') for p in world.findall('plugin')):
        system = ET.SubElement(world, 'plugin', filename='ignition-gazebo-sensors-system',
                               name='ignition::gazebo::systems::Sensors')
        ET.SubElement(system, 'render_engine').text = 'ogre2'
    add_workcell_sensor(world, optical_pose)
    # Match the single red finish of these loose bodies in the other engines.
    # Keep both the original visual meshes and all physics properties.
    for part in world.findall('model'):
        if part.get('name') in ('pickup_stepped', 'pickup_stepped_arch', 'pickup_stepped_mesh'):
            for material in part.findall('link/visual/material'):
                for field in ('ambient', 'diffuse'):
                    value = material.find(field)
                    if value is None:
                        value = ET.SubElement(material, field)
                    value.text = '0.85 0.2 0.15 1'
    data = ET.tostring(root, encoding='utf-8', xml_declaration=True)
    base = Path(runtime_root or os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
    output = base / 'gazebo_workcell' / hashlib.sha256(data).hexdigest()[:20]
    output.mkdir(parents=True, exist_ok=True)
    target = output / Path(world_file).name
    with TemporaryDirectory(dir=output) as scratch:
        candidate = Path(scratch) / target.name
        candidate.write_bytes(data)
        candidate.replace(target)
    return str(target)


def track_physics_engine(runtime_root=None):
    """The private DART physics plugin that Gazebo TrackController needs, or None.

    Fortress's system dartsim plugin lacks the contact-surface callback
    TrackController uses (gz-sim#2495): track and belt commands arrive but
    move nothing. scripts/provision_tracked_physics.py builds the
    Physics 5.4 plugin on SSD and writes native_tracks/receipt.json; it is
    used only when the plugin still matches its recorded hash.
    """
    root = Path(runtime_root or os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
    receipt = root / 'native_tracks' / 'receipt.json'
    try:
        engine = json.loads(receipt.read_text())
        plugin = Path(engine['engine'])
        if hashlib.sha256(plugin.read_bytes()).hexdigest() != engine['engine_sha256']:
            return None
    except (OSError, ValueError, KeyError):
        return None
    return engine
