"""Installed native robots in a mesh world: box twins, and standing on a mesh floor and on the plane beside it.

Usage: native_robots.py [robot ...]   (default: all with a native MJCF)

Pose: each robot box against its twin, largest corner error.
Standing: the robot is held in its home pose by stiff joints, set down 1 cm above the
surface, and its lowest collision point is read after 1 s. "before" attaches the world as
the plant did until 2027-01-02. Robots fixed to the world are not set down.
"""
import pathlib
import sys
import tempfile

import mujoco
import numpy as np
from robot_lab_mujoco.mujoco_spawner import _stage_world_meshes
from robot_lab_mujoco.world_collision import add_box_twins, attach_world
from robot_lab_utils.installed_assets import installed_profiles
from robot_lab_utils.native_control_kinematics import is_physical

BOX = int(mujoco.mjtGeom.mjGEOM_BOX)
CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
folder = pathlib.Path(tempfile.mkdtemp())
(folder / 'floor.obj').write_text('v -4 -4 3\nv 4 -4 3\nv 4 4 3\nv -4 4 3\nf 1 2 3\nf 1 3 4\n')
WORLD = _stage_world_meshes(f'''<mujoco><asset><mesh name="floor" file="{folder / 'floor.obj'}" inertia="shell"/></asset>
  <worldbody><geom type="plane" size="20 20 .1"/><geom type="mesh" mesh="floor"/></worldbody></mujoco>''')


def scene(path, fixed):
    spec, world = mujoco.MjSpec.from_file(path), mujoco.MjSpec.from_string(WORLD)
    for geom in list(spec.worldbody.geoms):
        spec.delete(geom)
    if fixed:
        attach_world(spec, world, 'environment_')
        add_box_twins(spec)
    else:
        spec.attach(world, frame=spec.worldbody.add_frame(), prefix='environment_')
    return spec.compile()


def start(model):
    data = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    return data


def lowest(model, data):
    """Lowest point of the robot's own collision shapes."""
    z = np.inf
    for geom in range(model.ngeom):
        if not model.geom_bodyid[geom] or not is_physical(model, geom):
            continue
        kind, size = int(model.geom_type[geom]), model.geom_size[geom]
        up = data.geom_xmat[geom].reshape(3, 3)[2]
        if kind == int(mujoco.mjtGeom.mjGEOM_MESH):
            mesh = model.geom_dataid[geom]
            begin = model.mesh_vertadr[mesh]
            reach = (model.mesh_vert[begin:begin + model.mesh_vertnum[mesh]] @ up).min()
        elif kind == BOX:
            reach = (CORNERS * size @ up).min()
        elif kind == int(mujoco.mjtGeom.mjGEOM_SPHERE):
            reach = -size[0]
        elif kind == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
            reach = -size[0] - size[1] * abs(up[2])
        elif kind == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            reach = -size[0] * np.hypot(up[0], up[1]) - size[1] * abs(up[2])
        else:
            reach = -np.linalg.norm(size * up)
        z = min(z, data.geom_xpos[geom][2] + reach)
    return z


def pose_error(model, data):
    """(boxes, largest corner error of their twins)."""
    boxes = [g for g in range(model.ngeom) if model.geom_bodyid[g] and model.geom_type[g] == BOX
             and (model.geom_contype[g] | model.geom_conaffinity[g]) & 1]
    twins = [g for g in range(model.ngeom) if (model.geom(g).name or '').startswith('box_twin_')]
    assert len(boxes) == len(twins), (len(boxes), len(twins))
    worst = 0.
    for box, twin in zip(boxes, twins):
        mesh = model.geom_dataid[twin]
        begin = model.mesh_vertadr[mesh]
        at = model.mesh_vert[begin:begin + 8] @ data.geom_xmat[twin].reshape(3, 3).T + data.geom_xpos[twin]
        at = (at - data.geom_xpos[box]) @ data.geom_xmat[box].reshape(3, 3)
        assert model.geom_bodyid[box] == model.geom_bodyid[twin]
        worst = max(worst, np.abs(np.abs(at) - model.geom_size[box]).max())
    return len(boxes), worst


def stand(model, height):
    """Lowest point above the surface after 1 s."""
    data = start(model)
    hinge = model.jnt_type > 1
    model.jnt_stiffness[hinge] = 3000
    model.qpos_spring[model.jnt_qposadr[hinge]] = data.qpos[model.jnt_qposadr[hinge]]
    model.dof_damping[6:] = 60
    model.actuator_gainprm[:] = model.actuator_biasprm[:] = 0
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    data.qpos[2] += height + .01 - lowest(model, data)
    for _ in range(int(1. / model.opt.timestep)):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    return lowest(model, data) - height


total = worst = 0
print('%-38s %5s  %s' % ('robot (floating base)', 'boxes', 'lowest point after 1 s [m]: mesh before, mesh after, plane before, plane after'))
for name, profile in installed_profiles('robots').items():
    path = profile.get('native_mjcf')
    if not path or sys.argv[1:] and name not in sys.argv[1:]:
        continue
    after = scene(path, True)
    boxes, error = pose_error(after, start(after))
    total, worst = total + boxes, max(worst, error)
    if after.njnt and after.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE and np.isfinite(lowest(after, start(after))):
        heights = [stand(scene(path, fixed), height) for height in (3., 0.) for fixed in (False, True)]
        print('%-38s %5d  %s' % (name, boxes, '  '.join('%7.3f' % value for value in heights)), flush=True)
print('%d boxes, largest twin corner error %.1e m' % (total, worst))
