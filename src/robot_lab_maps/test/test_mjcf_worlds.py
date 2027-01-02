"""Every registered map must exist for the MuJoCo backend.

MuJoCo needs an MJCF description of the environment.  When one is missing the
backend falls back to an empty stage, which looks exactly like a world that
loaded but is empty - so the generated worlds are checked in and their
agreement with the Gazebo sources is asserted here rather than discovered at
runtime.
"""
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
_PACKAGE = os.path.dirname(_HERE)
sys.path.insert(0, os.path.join(_PACKAGE, "tools"))

import gen_mjcf_worlds  # noqa: E402

_MAPS_DIR = os.path.join(_PACKAGE, "maps")
_MJCF_DIR = os.path.join(_PACKAGE, "mjcf")


def _source_worlds():
    worlds = {}
    for name in sorted(os.listdir(_MAPS_DIR)):
        path = os.path.join(_MAPS_DIR, name, "worlds", name + ".world")
        if os.path.isfile(path):
            worlds[name] = path
    return worlds


def test_rolling_resistance_uses_all_contact_dimensions():
    geoms = {name: ET.parse(os.path.join(_MJCF_DIR, name + ".xml")).find(".//body/geom")
             for name in ("arm_pick_place_can_side", "arm_pick_place_can")}
    assert geoms["arm_pick_place_can_side"].get("condim") == "6"
    assert geoms["arm_pick_place_can_side"].get("friction") == "1 0.005 0.0005"
    assert geoms["arm_pick_place_can"].get("condim") is None


def test_compound_has_one_free_joint_and_keeps_all_collision_frames(tmp_path):
    from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes

    world = tmp_path / "compound.world"
    world.write_text("""<sdf version="1.7"><world name="fixture">
        <model name="tool"><static>false</static><pose>1 2 3 0 0 0</pose>
          <link name="body"><pose>0.1 0 0 0 0 0</pose>
            <inertial><mass>0.45</mass></inertial>
            <collision name="block">
              <geometry><box><size>0.2 0.3 0.4</size></box></geometry>
              <surface><friction><ode><mu>0.6</mu></ode></friction></surface>
            </collision>
            <collision name="knob"><pose>0.3 0 0.1 0 0 0</pose>
              <geometry><sphere><radius>0.04</radius></sphere></geometry>
            </collision>
            <collision name="handle"><pose>0 0.2 0 0 1.5707963267948966 0</pose>
              <geometry><cylinder><radius>0.05</radius><length>0.3</length></cylinder></geometry>
            </collision>
          </link>
        </model>
        <model name="mixed"><static>false</static><link name="body">
          <inertial><mass>1</mass></inertial>
          <collision name="base"><geometry><box><size>1 1 1</size></box></geometry></collision>
          <collision name="unsupported"><geometry><plane><size>1 1</size></plane></geometry></collision>
        </link></model>
    </world></sdf>""")
    body, = extract_dynamic_bodies(world)
    assert body["name"] == "tool" and body["shape"] is None
    assert body["mu"] == 0.6 and body["inertia"] is None
    shapes, _ = extract_static_shapes(world, lambda _uri, _base: "", exclude_dynamic=True)
    assert {shape["model"] for shape in shapes} == {"mixed"}

    generated, _ = gen_mjcf_worlds.convert_world(world)
    compiled = ET.fromstring(generated).find("worldbody/body")
    assert compiled.get("pos") == "1 2 3"
    assert compiled.find("freejoint").get("name") == "tool_free"
    assert compiled.find("inertial") is None
    geoms = compiled.findall("geom")
    assert [geom.get("type") for geom in geoms] == ["box", "sphere", "cylinder"]
    assert [geom.get("pos") for geom in geoms] == ["0.1 0 0", "0.4 0 0.1", "0.1 0.2 0"]
    assert geoms[2].get("quat") == "0.707107 0 0.707107 0"
    assert sum(float(geom.get("mass")) for geom in geoms) == pytest.approx(0.45)
    assert geoms[0].get("friction") == "0.6 0.005 0.0001"


def test_mesh_payload_keeps_declared_inertia_and_one_free_body(tmp_path):
    mujoco = pytest.importorskip('mujoco')
    (tmp_path / 'foot.obj').write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
    source = tmp_path / 'mesh_payload.world'
    source.write_text('''<sdf version="1.7"><world name="bench">
      <model name="payload"><static>false</static><pose>0 0 0.5 0 0 0</pose><link name="body">
        <inertial><mass>0.06</mass><inertia><ixx>4.2e-05</ixx><iyy>4.5e-05</iyy><izz>3.1e-05</izz></inertia></inertial>
        <collision name="foot"><geometry><mesh><uri>foot.obj</uri><scale>0.06 0.06 0.02</scale></mesh></geometry></collision>
        <collision name="post"><pose>0.015 0.015 0.03 0 0 0</pose><geometry><cylinder>
          <radius>0.02</radius><length>0.04</length></cylinder></geometry></collision>
      </link></model></world></sdf>''')
    generated, skipped = gen_mjcf_worlds.convert_world(source)
    assert not skipped
    model = mujoco.MjModel.from_xml_string(generated)
    payload = model.body('payload')
    assert model.njnt == 1 and model.joint('payload_free').type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert payload.mass[0] == pytest.approx(.06)
    assert payload.inertia == pytest.approx([4.2e-05, 4.5e-05, 3.1e-05])
    assert payload.geomnum[0] == 2 and model.nmesh == 1
    mesh_geoms = [gid for gid in range(model.ngeom) if model.geom_type[gid] == mujoco.mjtGeom.mjGEOM_MESH]
    assert [model.geom_bodyid[gid] for gid in mesh_geoms] == [payload.id]
    data = mujoco.MjData(model)
    for _ in range(50):
        mujoco.mj_step(model, data)
    assert data.qpos[2] < .46


def test_off_centre_part_keeps_its_centre_of_mass_and_full_inertia():
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(os.path.join(_PACKAGE, 'mjcf', 'arm_pick_place_offset.xml'))
    part = model.body('pickup_offset')
    assert part.ipos == pytest.approx([.01667, 0., .00233])
    axes = np.zeros(9)
    mujoco.mju_quat2Mat(axes, part.iquat)
    axes = axes.reshape(3, 3)
    tensor = axes @ np.diag(part.inertia) @ axes.T
    assert tensor == pytest.approx(np.array([[4.81e-5, 0, 1.43e-5], [0, 8.44e-5, 0], [1.43e-5, 0, 6.51e-5]]), abs=1e-9)


_ARCH_WORLD = """<sdf version="1.7"><world name="arch_drop">
  <model name="ground"><static>true</static><link name="link"><collision name="c"><geometry>
    <box><size>2 2 0.1</size></box></geometry></collision></link><pose>0 0 -0.05 0 0 0</pose></model>
  <model name="post"><static>true</static><link name="link"><collision name="c"><geometry>
    <box><size>0.03 0.2 0.008</size></box></geometry></collision></link><pose>0 0 0.004 0 0 0</pose></model>
  <model name="arch"><static>false</static><pose>0 0 0.03 0 0 0</pose><link name="body">
    <inertial><mass>0.05</mass><inertia><ixx>2e-05</ixx><iyy>2e-05</iyy><izz>3e-05</izz></inertia></inertial>
    <collision name="foot"><geometry><mesh><uri>arch_foot.obj</uri><scale>1 1 1</scale></mesh></geometry></collision>
  </link></model></world></sdf>"""


def test_concave_payload_mesh_collides_as_convex_parts_not_its_hull(tmp_path):
    # MuJoCo collides a mesh as its convex hull: an arch dropped over a low post
    # would rest on the post. Its CoACD parts let it straddle the post instead.
    mujoco = pytest.importorskip('mujoco')
    pytest.importorskip('coacd')
    import shutil
    shutil.copy(os.path.join(_PACKAGE, 'maps', 'arm_pick_place_compound_arch', 'worlds', 'arch_foot.obj'), tmp_path)
    source = tmp_path / 'arch_drop.world'
    source.write_text(_ARCH_WORLD)
    generated, skipped = gen_mjcf_worlds.convert_world(str(source))
    assert not skipped
    parts = sorted(p.name for p in tmp_path.glob('arch_foot-*-hull*.obj'))
    assert len(parts) >= 3, parts                      # two legs and the top
    model = mujoco.MjModel.from_xml_string(generated)
    arch = model.body('arch')
    assert arch.geomnum[0] == len(parts) and arch.mass[0] == pytest.approx(.05)
    data = mujoco.MjData(model)
    for _ in range(1500):
        mujoco.mj_step(model, data)
    # The foot is 20 mm tall about its origin: on the floor its centre is at 10 mm; on the post at 18 mm.
    assert data.qpos[2] == pytest.approx(.010, abs=.002)
    # Regenerating reuses the written parts (no CoACD needed for a checked-in world).
    again, _ = gen_mjcf_worlds.convert_world(str(source))
    assert again == generated


class MjcfWorldTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.worlds = _source_worlds()

    def test_every_gazebo_world_has_an_mjcf_world(self):
        missing = [name for name in self.worlds
                   if not os.path.isfile(os.path.join(_MJCF_DIR, name + ".xml"))]
        self.assertEqual([], missing,
                         "run robot_lab_maps/tools/gen_mjcf_worlds.py")

    def test_checked_in_mjcf_matches_the_generator(self):
        """The committed MJCF is what the Gazebo source currently produces."""
        stale = []
        with tempfile.TemporaryDirectory() as scratch:
            for name, path in self.worlds.items():
                if name in gen_mjcf_worlds.SPECIALIZED_WORLDS:
                    continue
                generated, _ = gen_mjcf_worlds.convert_world(path, name, asset_dir=scratch)
                with open(os.path.join(_MJCF_DIR, name + ".xml")) as handle:
                    if (gen_mjcf_worlds.world_signature(handle.read(), _MJCF_DIR)
                            != gen_mjcf_worlds.world_signature(generated, scratch)):
                        stale.append(name)
        self.assertEqual([], stale, "regenerate with gen_mjcf_worlds.py")

    def test_every_mjcf_world_is_well_formed_and_has_geometry(self):
        for name in self.worlds:
            with self.subTest(world=name):
                root = ET.parse(os.path.join(_MJCF_DIR, name + ".xml")).getroot()
                self.assertEqual("mujoco", root.tag)
                worldbody = root.find("worldbody")
                self.assertIsNotNone(worldbody)
                self.assertTrue(worldbody.findall("geom"),
                                "%s has no geometry" % name)

    def test_assets_resolve_to_real_files(self):
        """A missing mesh, texture or height raster loses part of the world."""
        missing = []
        for name in self.worlds:
            root = ET.parse(os.path.join(_MJCF_DIR, name + ".xml")).getroot()
            for kind in ("mesh", "texture", "hfield"):
                for asset in root.iter(kind):
                    path = asset.get("file")
                    if path and not os.path.isfile(gen_mjcf_worlds.asset_path(path, _MJCF_DIR)):
                        missing.append("%s: %s" % (name, path))
        self.assertEqual([], missing)

    def test_assets_do_not_name_this_host(self):
        """An absolute path loads on the host that generated the world and nowhere else."""
        absolute = [(name, asset.get("file")) for name in self.worlds
                    for asset in ET.parse(os.path.join(_MJCF_DIR, name + ".xml")).getroot().iter()
                    if os.path.isabs(asset.get("file", ""))]
        self.assertEqual([], absolute, "regenerate with gen_mjcf_worlds.py")

    def test_obstacle_geometry_is_carried_over_from_the_source_world(self):
        """A box arena must not silently convert to a bare ground plane."""
        for name in ("nav_maze", "nav_obstacle", "nav_warehouse",
                     "terrain_stairs", "aerial_indoor"):
            with self.subTest(world=name):
                source = ET.parse(self.worlds[name]).getroot()
                boxes = sum(1 for el in source.iter()
                            if el.tag.rsplit("}", 1)[-1] == "box")
                root = ET.parse(os.path.join(_MJCF_DIR, name + ".xml")).getroot()
                geoms = root.find("worldbody").findall("geom")
                # Collision and visual describe the same box, so the MJCF
                # carries at most one geom per source box, and at least a
                # meaningful fraction of them.
                self.assertGreaterEqual(len(geoms), max(1, boxes // 2),
                                        "%s lost obstacle geometry" % name)

    def test_fallback_plane_is_visual_only_when_ground_box_exists(self):
        """Do not duplicate a source ground collision with a plane contact."""
        generated, _ = gen_mjcf_worlds.convert_world(
            self.worlds["nav_empty"], "nav_empty")
        root = ET.fromstring(generated)
        planes = [geom for geom in root.find("worldbody").findall("geom")
                  if geom.get("type") == "plane"]
        self.assertEqual(1, len(planes))
        self.assertEqual("0", planes[0].get("contype"))
        self.assertEqual("0", planes[0].get("conaffinity"))

    def test_visual_fallback_never_replaces_all_collision_geometry(self):
        with tempfile.TemporaryDirectory() as scratch:
            for name, path in self.worlds.items():
                generated, _ = gen_mjcf_worlds.convert_world(path, name, asset_dir=scratch)
                root = ET.fromstring(generated)
                geoms = root.find("worldbody").findall("geom")
                fallbacks = [geom for geom in geoms
                             if geom.get("type") == "plane"
                             and geom.get("contype") == "0"
                             and geom.get("conaffinity") == "0"]
                if fallbacks:
                    self.assertTrue(
                        any(geom.get("type") != "plane" for geom in geoms),
                        f"{name}: visual fallback removed all collision geometry")

    def test_actors_are_skipped_and_reported(self):
        """Scripted movers are not static geometry; they must not be silent."""
        _, skipped = gen_mjcf_worlds.convert_world(
            self.worlds["nav_dynamic"], "nav_dynamic")
        self.assertTrue(any("actor" in note for note in skipped),
                        "moving actors were dropped without a note")


if __name__ == "__main__":
    unittest.main()
