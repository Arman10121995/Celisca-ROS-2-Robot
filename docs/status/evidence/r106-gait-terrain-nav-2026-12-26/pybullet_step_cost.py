"""Bullet step and scan time of the multi-leg models on the flat floor and on the relief triangles.

The relief rooms ran at 0.06 of real time in PyBullet, the flat rooms at 0.36-0.69.
Every case steps the same standing robot in DIRECT mode at 1000 Hz:
flat     the 6 m floor as one box
relief   the relief as the simulator loads it (concave triangle mesh)
margin   the same, with a 1 mm collision margin on the terrain
feet     the same, but only the foot links may touch the terrain
coarse   every second height sample (a quarter of the triangles)
"""
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import pybullet as p
import yaml
from ament_index_python.packages import get_package_share_directory
from robot_lab_utils.heightfield import heightfield_grid, write_obj

ROBOTS = get_package_share_directory('robot_lab_robots')
MAPS = get_package_share_directory('robot_lab_maps')
OUT = sys.argv[1]
SECONDS = 2.0


def terrain(world):
    """The heightmap record of a relief world, as the SDF loader passes it on."""
    folder = os.path.join(MAPS, 'maps', world, 'worlds')
    geometry = ET.parse(os.path.join(folder, world + '.world')).find('.//collision/geometry/heightmap')
    return dict(type='heightmap', heightmap=os.path.join(folder, geometry.findtext('uri')),
                size=[float(v) for v in geometry.findtext('size').split()])


def urdf(robot):
    """The model's URDF with its package paths made absolute."""
    source = os.path.join(ROBOTS, robot, 'urdf', robot + '.urdf')
    text = open(source).read().replace('package://robot_lab_robots', ROBOTS)
    target = os.path.join(OUT, robot + '.urdf')
    open(target, 'w').write(text)
    return target


def floor(case, shape):
    if case == 'flat':
        body = p.createCollisionShape(p.GEOM_BOX, halfExtents=[3, 3, .05])
        return p.createMultiBody(0, body, basePosition=[0, 0, -.05]), 0
    vertices, faces = heightfield_grid(shape, samples=2 if case == 'coarse' else None)
    path = os.path.join(OUT, case + '.obj')
    write_obj(vertices, faces, path)
    body = p.createCollisionShape(p.GEOM_MESH, fileName=path, flags=p.GEOM_FORCE_CONCAVE_TRIMESH)
    return p.createMultiBody(0, body), len(faces)


def measure(robot, world, case):
    client = p.connect(p.DIRECT)
    try:
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(.001)
        ground, triangles = floor(case, terrain(world))
        config = yaml.safe_load(open(os.path.join(ROBOTS, robot, 'config', 'gait.yaml')))
        body = p.loadURDF(urdf(robot), [0, 0, .5], flags=p.URDF_USE_INERTIA_FROM_FILE)
        joints = {p.getJointInfo(body, i)[1].decode(): i for i in range(p.getNumJoints(body))}
        links = {p.getJointInfo(body, i)[12].decode(): i for i in range(p.getNumJoints(body))}
        moving = [i for i in joints.values() if p.getJointInfo(body, i)[2] != p.JOINT_FIXED]
        named = {joints[n]: float(v) for leg in config['legs'] for n, v in zip(leg['joints'], leg['initial'])}
        for index in moving:
            p.resetJointState(body, index, named.get(index, 0.))
        for index in range(-1, p.getNumJoints(body)):
            p.setCollisionFilterGroupMask(body, index, 2, 1)
        p.setCollisionFilterGroupMask(ground, -1, 1, 3)
        if case == 'margin':
            p.changeDynamics(ground, -1, collisionMargin=.001)
        if case == 'feet':
            for name, index in list(links.items()) + [('base', -1)]:
                if 'foot' not in name:
                    p.setCollisionFilterPair(body, ground, index, -1, 0)
        low = min(p.getAABB(body, i)[0][2] for i in range(-1, p.getNumJoints(body)))
        position, turn = p.getBasePositionAndOrientation(body)
        p.resetBasePositionAndOrientation(body, [position[0], position[1], position[2] - low + .045], turn)
        spent = 0.
        for step in range(int((1 + SECONDS) / .001)):
            for index in moving:
                p.setJointMotorControl2(body, index, p.POSITION_CONTROL, targetPosition=named.get(index, 0.),
                                        force=5., positionGain=.1, velocityGain=1.)
            start = time.perf_counter()
            p.stepSimulation()
            if step >= 1000:
                spent += time.perf_counter() - start
        origin = list(p.getBasePositionAndOrientation(body)[0])
        origin[2] += .1
        rays = [[origin[0] + 8 * math.cos(math.radians(a)), origin[1] + 8 * math.sin(math.radians(a)), origin[2]]
                for a in range(360)]
        start = time.perf_counter()
        for _ in range(20):
            p.rayTestBatch([origin] * 360, rays)
        return dict(robot=robot, world=world, case=case, triangles=triangles, links=len(links),
                    step_ms=round(spent / SECONDS, 4), scan_ms=round((time.perf_counter() - start) * 50, 3),
                    contacts=len(p.getContactPoints(bodyA=body, bodyB=ground)), base_z=round(origin[2] - .1, 4))
    finally:
        p.disconnect(client)


rows = []
for robot, world in (('hexapod_ros2', 'gait_low_relief_room'), ('lab_octopod', 'gait_low_relief_room'),
                     ('lab_octopod', 'gait_rough_relief_room'), ('lab_centipede', 'gait_rough_relief_room')):
    for case in ('flat', 'relief', 'margin', 'feet', 'coarse'):
        rows.append(measure(robot, world, case))
        print(rows[-1], flush=True)
        json.dump(rows, open(os.path.join(OUT, 'pybullet-step-cost.json'), 'w'), indent=1)
