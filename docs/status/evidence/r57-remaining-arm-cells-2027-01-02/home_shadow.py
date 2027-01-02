"""How much of both table areas the arm at Home hides from the camera above them: home_shadow.py ROBOT [ROBOT ...]."""
import sys
from pathlib import Path

import mujoco
import numpy as np

from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_utils.installed_assets import installed_profiles

CAMERA = np.array([.64, 0., .95])
for robot in sys.argv[1:]:
    profile = installed_profiles('robots')[robot]
    urdf = Path(profile['xacro']).read_text()
    model = mujoco.MjModel.from_xml_string(_build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r'))
    data = mujoco.MjData(model)
    for name, position in profile['articulation']['home'].items():
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint >= 0:
            data.qpos[model.jnt_qposadr[joint]] = position
    mujoco.mj_forward(model, data)
    hidden, rays, geom = 0, 0, np.zeros(1, np.int32)
    # The cube's centre lies within 0.08 m of a table's centre; its corners reach 0.03 m further.
    for table in (-.25, .25):
        for dx in np.linspace(-.11, .11, 45):
            for dy in np.linspace(-.11, .11, 45):
                ray = np.array([.5 + dx, table + dy, .30]) - CAMERA
                length = np.linalg.norm(ray)
                hit = mujoco.mj_ray(model, data, CAMERA, ray / length, None, 1, -1, geom)
                hidden += 0 <= hit < length - .01
                rays += 1
    print(f'{robot}: {hidden} of {rays} rays hidden', flush=True)
