import sys, yaml, numpy as np, mujoco
from pathlib import Path
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_mujoco.arm_pick_place import ArmSpec, ArmScene, Box
urdf = Path(sys.argv[1]).read_text()
mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r')
spec = ArmSpec.from_config(yaml.safe_load(open(sys.argv[2]))['robots']['asset_hello_stretch3']['pick_place'])
scene = ArmScene(mjcf, spec, [], Box('c', [0, 0, -5], [1, 0, 0, 0], [.04]*3), held={})
m, d = scene.model, scene.data
body = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
pairs = {}
for y in np.arange(-1.75, 4.01, .25):
    for p in np.arange(-1.57, .57, .1):
        for r in (-1.5, 0., 1.5):
            scene.set_joints(dict(joint_lift=1., joint_arm_l3=.1, joint_wrist_yaw=y, joint_wrist_pitch=p, joint_wrist_roll=r, joint_gripper_finger_right=0.))
            for c in d.contact[:d.ncon]:
                if c.dist < -1e-3:
                    k = tuple(sorted((body(c.geom1), body(c.geom2))))
                    pairs.setdefault(k, []).append((round(y, 2), round(p, 2), r, round(c.dist*1000, 1)))
for k, v in pairs.items():
    print(k, len(v), 'worst', min(v, key=lambda e: e[3]), 'examples', v[:3])
