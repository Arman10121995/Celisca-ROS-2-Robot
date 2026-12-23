"""Meshes staged for the MuJoCo importer keep each source file apart (2026-12-23)."""
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("rclpy")

from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf  # noqa: E402

FACES = 'f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n'


def tetrahedron(path, size):
    path.parent.mkdir(exist_ok=True)
    path.write_text('v 0 0 0\nv %g 0 0\nv 0 %g 0\nv 0 0 %g\n' % (size, size, size)+FACES)
    return path


def test_a_collision_mesh_is_not_replaced_by_the_visual_mesh_of_the_same_name(tmp_path):
    visual, collision = tetrahedron(tmp_path/'visual/part.obj', 1.), tetrahedron(tmp_path/'collision/part.obj', .01)
    urdf = '''<robot name="mesh_staging"><link name="world"/><joint name="weld" type="fixed"><parent link="world"/>
      <child link="base"/></joint><link name="base"><inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
      <visual><geometry><mesh filename="%s"/></geometry></visual>
      <collision><geometry><mesh filename="%s"/></geometry></collision></link></robot>''' % (visual, collision)
    model = mujoco.MjModel.from_xml_string(_build_mjcf_from_urdf(urdf, {}, robot_name='mesh_staging'))
    solid = [g for g in range(model.ngeom) if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_contype[g]]
    assert len(solid) == 1 and model.geom_rbound[solid[0]] < .02
