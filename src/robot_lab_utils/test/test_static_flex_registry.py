"""Private static mesh acceleration is opt-in and bound to the compared files."""
import json
from pathlib import Path

import pytest

from robot_lab_utils import static_flex_registry as registry


def test_private_engine_bound_to_compared_map_and_library(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_LAB_RUNTIME_ROOT', str(tmp_path))
    xml = tmp_path/'celisca_floor_1.xml'
    mesh = tmp_path/'floor.obj'
    mesh.write_text('v 0 0 0')
    xml.write_text('<mujoco><asset><mesh file="floor.obj"/></asset></mujoco>')
    private = tmp_path/'private build'/registry.LIBRARY
    private.parent.mkdir()
    private.write_bytes(b'engine')
    read = Path.read_text
    monkeypatch.setattr(Path, 'read_text', lambda path: (
        '0-1 r-xp 0 00:01 1 ' + str(private) if str(path) == '/proc/self/maps' else read(path)))
    assert not registry.available('mujoco', 'labbot', xml.stem)
    record = dict(version='3.12.0', world=str(xml), steps=400, reuse_calls=398, flex_contacts=1)
    for changes in (dict(reuse_calls=0), dict(flex_contacts=0), dict(robot='labbot')):
        with pytest.raises(ValueError):
            registry.register(xml, dict(record, **changes))
    receipt = registry.register(xml, record)
    assert json.loads(receipt.read_text())['probe'] == record
    assert registry.available('mujoco', 'labbot', xml.stem)
    assert registry.available('mujoco', 'bumperbot', xml.stem)
    assert not registry.available('mujoco', 'labbot', 'dataset_hospital')
    assert not registry.available('mujoco', 'unitree_a1', xml.stem)
    assert not registry.available('isaac', 'labbot', xml.stem)
    inherited = dict(LD_LIBRARY_PATH='/old')
    env = registry.environment('labbot', xml, inherited)
    assert env == {'ROBOT_LAB_STATIC_FLEX': '1', 'LD_LIBRARY_PATH': str(private.parent)+':/old'}
    assert inherited == {'LD_LIBRARY_PATH': '/old'}
    for path in (xml, mesh, private):
        data = path.read_bytes()
        path.write_bytes(data+b'changed')
        with pytest.raises(ValueError, match='changed'):
            registry.environment('labbot', xml, inherited)
        path.write_bytes(data)
    private.unlink()
    with pytest.raises(ValueError, match='register'):
        registry.environment('labbot', xml, inherited)
