"""R9.1: the BlueROV2 Heavy meshes are swapped to their MIT copies only when the geometry matches (2026-12-09)."""
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.bluerov_source import MIT_MESHES, collada_geometry, use_mit_meshes

DAE = '''<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
 <library_geometries><geometry id="g"><mesh>
  <source id="p"><float_array id="pa" count="9">{points}</float_array></source>
  <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
 </mesh></geometry></library_geometries>
 <library_visual_scenes><visual_scene id="s"><node><matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix></node></visual_scene></library_visual_scenes>
</COLLADA>'''


def write(path, points):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(DAE.format(points=points))
    return path


def test_same_geometry_in_another_order_is_swapped(tmp_path):
    uri = 'model://bluerov2_heavy/meshes/bluerov2_heavy.dae'
    source = write(tmp_path/'src/hull.dae', '0 0 0 1 0 0 0 1 0')
    write(tmp_path/'mit'/MIT_MESHES[uri], '0 1 0 0 0 0 1 0 0')
    document = ET.fromstring('<robot><link><visual><geometry><mesh filename="%s"/></geometry></visual></link></robot>' % source)
    checked = use_mit_meshes(document, dict(meshes={uri: str(source)}), tmp_path/'mit')
    assert document.find('.//mesh').get('filename') == str(tmp_path/'mit'/MIT_MESHES[uri])
    assert checked[uri]['vertices'] == 3 and collada_geometry(source)[1] == collada_geometry(tmp_path/'mit'/MIT_MESHES[uri])[1]


def test_different_geometry_is_refused(tmp_path):
    uri = 'model://bluerov2_heavy/meshes/t200_cw_prop.dae'
    source = write(tmp_path/'src/prop.dae', '0 0 0 1 0 0 0 1 0')
    write(tmp_path/'mit'/MIT_MESHES[uri], '0 0 0 1 0 0 0 1.01 0')
    document = ET.fromstring('<robot><link><visual><geometry><mesh filename="%s"/></geometry></visual></link></robot>' % source)
    with pytest.raises(ValueError, match='differs'):
        use_mit_meshes(document, dict(meshes={uri: str(source)}), tmp_path/'mit')
