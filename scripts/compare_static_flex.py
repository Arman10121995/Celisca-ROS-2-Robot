#!/usr/bin/env python3
"""Compare contacts and trajectory with and without reuse on an unchanged static world."""
import argparse
import hashlib
import json
from pathlib import Path
import statistics
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from robot_lab_mujoco.static_flex_step import StaticFlexStep
from robot_lab_mujoco.world_collision import (
    StaticFlexCulling, add_static_mesh_collisions, configure_world_midphase)


def world(path):
    root = ET.parse(path).getroot()
    for mesh in root.findall('asset/mesh'):
        mesh.set('file', str((path.parent / mesh.get('file')).resolve()))
    # Imported Gazebo worlds can contain Collada. Stage them just as the
    # bridge does, before deriving flex triangles or compiling the model.
    if any(Path(mesh.get('file')).suffix.lower() not in {'.obj', '.stl', '.msh'}
           for mesh in root.findall('asset/mesh')):
        from robot_lab_mujoco.mujoco_spawner import _stage_world_meshes
        root = ET.fromstring(_stage_world_meshes(ET.tostring(root, encoding='unicode')))
    else:
        for mesh in root.findall('asset/mesh'):
            mesh.set('maxhullvert', '4')
        add_static_mesh_collisions(root)
    if root.find('deformable/flex') is None:
        raise ValueError('Pass a flattened Robot Lab world with collidable mesh geometry')
    # Place a free probe on the largest triangle. Test a real flex contact,
    # even when the map has a separate flat floor underneath.
    area, start = 0., None
    for part in root.findall('deformable/flex'):
        vertices = np.fromstring(part.get('vertex'), sep=' ').reshape(-1, 3)
        triangles = vertices[np.fromstring(part.get('element'), sep=' ', dtype=int).reshape(-1, 3)]
        normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
        sizes = np.linalg.norm(normals, axis=1)
        i = sizes.argmax()
        if sizes[i] > area:
            area = sizes[i]
            normal = normals[i]/area
            start = triangles[i].mean(axis=0) + normal * (.049 if normal[2] >= 0 else -.049)
    body = ET.SubElement(root.find('worldbody'), 'body', name='probe', pos=' '.join(map(str, start)))
    ET.SubElement(body, 'freejoint')
    ET.SubElement(body, 'geom', type='sphere', size='.05', mass='1')
    xml = ET.tostring(root, encoding='unicode')
    model = mujoco.MjModel.from_xml_string(xml)
    configure_world_midphase(model, 'off')
    return model, hashlib.sha256(xml.encode()).hexdigest()


def _wheel_channels(model, robot="labbot"):
    """Match two differential drive actuators in a complete ROS bridge scene."""
    joint_pattern = {'labbot': 'labbot_{}_wheel_joint', 'bumperbot': 'wheel_{}_joint'}[robot]
    channels = []
    for side in ('left', 'right'):
        joint = model.joint(joint_pattern.format(side))
        motors = np.flatnonzero((model.actuator_trnid[:, 0] == joint.id)
                                & (model.actuator_trntype == mujoco.mjtTrn.mjTRN_JOINT))
        if len(motors) != 1:
            raise ValueError(f'Expected one velocity actuator for {joint.name}')
        channels.append((int(motors[0]), int(model.jnt_bodyid[joint.id])))
    if model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE or model.nu != 2:
        raise ValueError(f'Expected {robot} with a free base and two wheel motors')
    return channels


def compare(model, steps, spawn=None, robot='labbot'):
    baseline, candidate = mujoco.MjData(model), mujoco.MjData(model)
    reuse = StaticFlexStep(mujoco, model, candidate)
    culling = StaticFlexCulling(model, baseline)
    timings = [[], []]
    contacts = 0
    wheels = _wheel_channels(model, robot) if spawn is not None else []
    wheel_steps, travel = np.zeros((2, 2), dtype=int), [0., 0.]
    half = steps // 2
    for i in range(steps):
        if i in (0, steps//2):
            start_xy = None
            culling.restore(model)
            for data in (baseline, candidate):
                mujoco.mj_resetData(model, data)
                if wheels:
                    data.qpos[:3] = spawn[:3]
                    data.qpos[3:7] = [np.cos(spawn[3]/2), 0., 0., np.sin(spawn[3]/2)]
                else:
                    data.qvel[:2] = [.15, -.08]
                mujoco.mj_forward(model, data)
        segment = int(i >= half)
        if wheels:
            # First settle, then drive straight and (after reset) on a curve.
            ramp = min(1., max(0., (baseline.time - .5) / .2))
            for (motor, _), rate in zip(wheels, (3. if segment else 5., 5.)):
                baseline.ctrl[motor] = candidate.ctrl[motor] = rate * ramp
        # Both steps see the identical masks. The two data objects remain independent.
        culling.update(model, baseline)
        for k in ((0, 1) if i % 2 else (1, 0)):
            fn, data = (mujoco.mj_step, baseline) if k == 0 else (reuse.step, candidate)
            start = time.perf_counter_ns()
            fn(model, data)
            timings[k].append(time.perf_counter_ns()-start)
        if candidate.ncon != baseline.ncon:
            raise RuntimeError(f'Contact count differs on step {i}')
        contacts += np.count_nonzero(np.any(baseline.contact.flex >= 0, axis=1)) if baseline.ncon else 0
        if wheels and baseline.time > .5:
            if abs(baseline.qpos[3])**2 + abs(baseline.qpos[6])**2 < .95:
                raise RuntimeError(f'{robot} tipped on step {i}')
            if start_xy is None:
                start_xy = baseline.qpos[:2].copy()
            travel[segment] = max(travel[segment], float(np.linalg.norm(baseline.qpos[:2]-start_xy)))
            if baseline.ncon:
                geom = baseline.contact.geom
                bodies = np.where(geom >= 0, model.geom_bodyid[np.maximum(geom, 0)], -1)
                ground = (bodies == 0) | (baseline.contact.flex >= 0)
                for k, (_, body) in enumerate(wheels):
                    wheel_steps[segment, k] += int(np.any((bodies == body) & ground[:, ::-1]))
        pairs = [(baseline, candidate, ('qpos', 'qvel', 'qacc', 'efc_force')),
                 (baseline.contact, candidate.contact, ('flex', 'elem', 'geom', 'pos', 'dist', 'frame'))]
        if i in (1, steps//2+1, steps-1):
            pairs.append((baseline, candidate, ('flexvert_xpos', 'flexelem_aabb')))
        for first, second, fields in pairs:
            for field in fields:
                left, right = getattr(first, field), getattr(second, field)
                if not np.array_equal(left, right) or not np.isfinite(left).all():
                    raise RuntimeError(f'{field} mismatch or non-finite value on step {i}')
    if wheels and (wheel_steps.min() < 10 or min(travel) < .02):
        raise RuntimeError(f'Insufficient wheel contacts {wheel_steps} or motion {travel}')
    if (not wheels and not contacts) or reuse.reused != steps-2:
        raise RuntimeError(f'Expected flex contacts and {steps-2} reuse calls, saw {contacts} and {reuse.reused}')
    metadata = dict(robot=robot, spawn=spawn, wheel_contact_steps=wheel_steps.tolist(), peak_travel_m=travel,
                 timestep_s=model.opt.timestep) if wheels else {}
    return dict(**metadata, integrator=int(model.opt.integrator), steps=steps, reuse_calls=reuse.reused, flex_contacts=int(contacts),
                baseline_median_ms=statistics.median(timings[0])/1e6,
                reuse_median_ms=statistics.median(timings[1])/1e6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path)
    parser.add_argument('--steps', type=int, default=400)
    spawns = parser.add_mutually_exclusive_group()
    for robot in ('labbot', 'bumperbot'):
        spawns.add_argument(f'--{robot}-spawn', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'),
                            help=f'Use a complete bridge XML dump including {robot} instead of adding a sphere')
    parser.add_argument('--implicit-wheels', action='store_true',
                        help='Use implicitfast for both sides of a robot comparison, as in the launch option')
    parser.add_argument('--register', action='store_true',
                        help='Offer this private engine and world in the GUI after a successful sphere comparison')
    args = parser.parse_args()
    robot = 'bumperbot' if args.bumperbot_spawn is not None else 'labbot'
    spawn = args.bumperbot_spawn or args.labbot_spawn
    if args.implicit_wheels and spawn is None:
        parser.error('Implicit wheel integration requires a robot spawn')
    if args.register and spawn is not None:
        parser.error('Register the original world XML using the sphere comparison')
    if args.steps < 8:
        parser.error('Use at least eight steps')
    if spawn is None:
        model, digest = world(args.world)
    else:
        if not np.isfinite(spawn).all():
            parser.error('Spawn must be finite')
        model = mujoco.MjModel.from_xml_path(str(args.world))
        configure_world_midphase(model, 'auto')
        if args.implicit_wheels:
            model.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        digest = hashlib.sha256(args.world.read_bytes()).hexdigest()
    result = dict(world=str(args.world), version=mujoco.mj_versionString(),
                  xml_sha256=digest, flex_elements=model.nflexelem,
                  **compare(model, args.steps, spawn, robot))
    if args.register:
        from robot_lab_utils.static_flex_registry import register
        register(args.world, result)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
