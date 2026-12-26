"""Per-world opt-in to a locally compared MuJoCo build. No MuJoCo dependency in the GUI."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


LIBRARY = 'libmujoco.so.3.12.0'
WORLDS = ('celisca_floor_1', 'dataset_hospital')
ROBOTS = ('bumperbot', 'labbot')


def _root():
    return Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')).resolve()


def _hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _mesh_hashes(world):
    """Cover referenced files too, including a symlink retargeted after registration."""
    root = ET.parse(world).getroot()
    names = {node.attrib['file'] for node in root.findall('asset/mesh[@file]')}
    return {name: _hash(world.parent / name) for name in sorted(names)}


def _receipt(world):
    if world not in WORLDS:
        raise ValueError('This world is outside the static flex experiment')
    return _root()/'static-flex'/f'{world}.json'


def _check_library(path):
    path = path.resolve(strict=True)
    if path.name != LIBRARY or not path.is_relative_to(_root()) or not path.is_file():
        raise ValueError('Expected the private MuJoCo library in the runtime store')
    return path


def register(world, comparison):
    """Called only by the sphere comparator after the exact comparison succeeds."""
    path = _receipt(world.stem)
    if (comparison['steps'] < 400 or comparison['reuse_calls'] != comparison['steps'] - 2
            or comparison['flex_contacts'] < 1 or comparison.get('robot')
            or comparison['version'] != '3.12.0' or comparison['world'] != str(world)):
        raise ValueError('Need a completed 400-step or longer contact comparison for this world')
    # Record the library actually mapped by the bindings, never one supplied
    # separately on the command line.
    matches = {Path(line.split(None, 5)[-1]) for line in Path('/proc/self/maps').read_text().splitlines()
               if line.endswith('/' + LIBRARY)}
    if len(matches) != 1:
        raise ValueError('Cannot identify a unique loaded MuJoCo library')
    library = _check_library(matches.pop())
    path.parent.mkdir(parents=True, exist_ok=True)
    record = dict(probe=comparison, library=str(library), library_sha256=_hash(library),
                  world_sha256=_hash(world), mesh_sha256=_mesh_hashes(world), map=world.stem)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as handle:
        json.dump(record, handle, indent=2, allow_nan=False)
    os.replace(handle.name, path)
    return path


def available(simulator, robot, world):
    """Quick selector check. The launch rechecks both files before loading anything."""
    return simulator == 'mujoco' and robot in ROBOTS and world in WORLDS and _receipt(world).is_file()


def environment(robot, xml, inherited):
    world = Path(xml)
    if robot not in ROBOTS:
        raise ValueError('Static flex acceleration is available for Labbot and Bumperbot only')
    try:
        record = json.loads(_receipt(world.stem).read_text())
        library = _check_library(Path(record['library']))
        if (record['map'] != world.stem or record['world_sha256'] != _hash(world)
                or record['mesh_sha256'] != _mesh_hashes(world)
                or record['library_sha256'] != _hash(library)):
            raise ValueError('The world XML, a linked mesh or the engine changed')
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError) as exc:
        raise ValueError('Run the static flex comparison with --register again: ' + str(exc)) from exc
    directories = [str(library.parent)]
    if inherited.get('LD_LIBRARY_PATH'):
        directories.append(inherited['LD_LIBRARY_PATH'])
    return {'ROBOT_LAB_STATIC_FLEX': '1', 'LD_LIBRARY_PATH': os.pathsep.join(directories)}
