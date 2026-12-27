"""Step time in the relief rooms, with the plant that let static bodies touch each other and the present one.

static_contacts.py OUT OLD_PLANT.py: the world as pybullet_spawner builds it
(ground plane, relief triangles, walls) and the standing robot, 1000 Hz.
"""
import importlib.util
import json
import os
import sys
import time

import pybullet as p
import pybullet_data
from ament_index_python.packages import get_package_share_directory
from robot_lab_pybullet.gait_plant import GaitPlant
from robot_lab_utils.gait_model import load_model
from robot_lab_utils.heightfield import heightfield_grid, write_obj
from robot_lab_utils.robot_description import load_description
from robot_lab_utils.sdf_world import extract_static_shapes, uri_resolver

OUT, OLD = sys.argv[1:]
spec = importlib.util.spec_from_file_location('old_plant', OLD)
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)
ROBOTS, MAPS = (get_package_share_directory(n) for n in ('robot_lab_robots', 'robot_lab_maps'))
rows = []
for robot, world in (('hexapod_ros2', 'gait_low_relief_room'), ('lab_octopod', 'gait_low_relief_room'),
                     ('lab_octopod', 'gait_rough_relief_room'), ('lab_centipede', 'gait_rough_relief_room')):
    for name, plant_type in (('before', old.GaitPlant), ('after', GaitPlant)):
        client = p.connect(p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(.001)
        p.loadURDF('plane.urdf')
        shapes, skipped = extract_static_shapes(os.path.join(MAPS, 'maps', world, 'worlds', world + '.world'),
                                                uri_resolver([], get_package_share_directory), exclude_dynamic=True)
        for shape in shapes:
            if shape['type'] == 'heightmap':
                path = os.path.join(OUT, world + '.obj')
                write_obj(*heightfield_grid(shape), path)
                form = p.createCollisionShape(p.GEOM_MESH, fileName=path, flags=p.GEOM_FORCE_CONCAVE_TRIMESH)
            else:
                assert shape['type'] == 'box', shape
                form = p.createCollisionShape(p.GEOM_BOX, halfExtents=[v / 2 for v in shape['size']])
            w, x, y, z = shape.get('orientation', [1, 0, 0, 0])
            p.createMultiBody(0, form, -1, shape['position'], [x, y, z, w])
        folder = os.path.join(ROBOTS, robot)
        text = load_description(os.path.join(folder, 'urdf', robot + '.urdf'))
        model = load_model(text, os.path.join(folder, 'config', 'gait.yaml'))
        source = os.path.join(OUT, robot + '.urdf')
        open(source, 'w').write(text.replace('package://robot_lab_robots', ROBOTS))
        body = p.loadURDF(source, [0, 0, .5], flags=p.URDF_USE_INERTIA_FROM_FILE)
        plant = plant_type(p, body, text, model.pd_config(), {})
        plant.seed()
        low = min(p.getAABB(body, i)[0][2] for i in range(-1, p.getNumJoints(body)))
        position, turn = p.getBasePositionAndOrientation(body)
        p.resetBasePositionAndOrientation(body, [*position[:2], position[2] - low + .045], turn)
        for _ in range(500):
            plant.step(0.)
            p.stepSimulation()
        spent = 0.
        for _ in range(500):
            plant.step(0.)
            start = time.perf_counter()
            p.stepSimulation()
            spent += time.perf_counter() - start
        contacts = p.getContactPoints()
        rows.append(dict(robot=robot, world=world, plant=name, static_bodies=len(shapes) + 1, skipped=skipped,
                         step_ms=round(spent * 2, 3), robot_contacts=sum(body in c[1:3] for c in contacts),
                         static_contacts=sum(body not in c[1:3] for c in contacts),
                         base_z=round(p.getBasePositionAndOrientation(body)[0][2], 4)))
        print(rows[-1], flush=True)
        p.disconnect(client)
json.dump(rows, open(os.path.join(OUT, 'static-contacts.json'), 'w'), indent=1)
