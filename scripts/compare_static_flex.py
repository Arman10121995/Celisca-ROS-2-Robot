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
        mesh.set('maxhullvert', '4')
    if not add_static_mesh_collisions(root):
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


def compare(model, steps):
    baseline, candidate = mujoco.MjData(model), mujoco.MjData(model)
    reuse = StaticFlexStep(mujoco, model, candidate)
    culling = StaticFlexCulling(model, baseline)
    timings = [[], []]
    contacts = 0
    for i in range(steps):
        if i in (0, steps//2):
            culling.restore(model)
            for data in (baseline, candidate):
                mujoco.mj_resetData(model, data)
                data.qvel[:2] = [.15, -.08]
                mujoco.mj_forward(model, data)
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
        pairs = [(baseline, candidate, ('qpos', 'qvel', 'qacc', 'efc_force')),
                 (baseline.contact, candidate.contact, ('flex', 'elem', 'geom', 'pos', 'dist', 'frame'))]
        if i in (1, steps//2+1, steps-1):
            pairs.append((baseline, candidate, ('flexvert_xpos', 'flexelem_aabb')))
        for first, second, fields in pairs:
            for field in fields:
                left, right = getattr(first, field), getattr(second, field)
                if not np.array_equal(left, right) or not np.isfinite(left).all():
                    raise RuntimeError(f'{field} mismatch or non-finite value on step {i}')
    if not contacts or reuse.reused != steps-2:
        raise RuntimeError(f'Expected flex contacts and {steps-2} reuse calls, saw {contacts} and {reuse.reused}')
    return dict(steps=steps, reuse_calls=reuse.reused, flex_contacts=int(contacts),
                baseline_median_ms=statistics.median(timings[0])/1e6,
                reuse_median_ms=statistics.median(timings[1])/1e6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path)
    parser.add_argument('--steps', type=int, default=400)
    args = parser.parse_args()
    if args.steps < 8:
        parser.error('Use at least eight steps')
    model, digest = world(args.world)
    print(json.dumps(dict(world=str(args.world), version=mujoco.mj_versionString(),
                          xml_sha256=digest, flex_elements=model.nflexelem,
                          **compare(model, args.steps)), indent=2))


if __name__ == '__main__':
    main()
