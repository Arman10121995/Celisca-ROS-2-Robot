import sys, yaml, numpy as np, math
from pathlib import Path
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_mujoco.arm_pick_place import ArmSpec, ArmScene, Box, top_down_rotation
urdf = Path(sys.argv[1]).read_text()
mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r')
spec = ArmSpec.from_config(yaml.safe_load(open(sys.argv[2]))['robots']['asset_hello_stretch3']['pick_place'])
scene = ArmScene(mjcf, spec, [], Box('c', [0, 0, -5], [1, 0, 0, 0], [.04]*3), held={})
seed = dict(joint_lift=.9, joint_arm_l3=.05, joint_wrist_yaw=0., joint_wrist_pitch=-1.57, joint_wrist_roll=0.)
f = {'joint_gripper_finger_right': .3}
for yaw in (0., math.pi/2, math.pi, -math.pi/2):
    for y in (-.42, -.55, -.65, -.72, -.78):
        q = scene.solve([-.02, y, .75], top_down_rotation(yaw), seed, f)
        print('yaw %.2f y %.2f' % (yaw, y), None if q is None else {k: round(v, 3) for k, v in q.items()})
scene.set_joints(dict(seed, joint_arm_l3=.13))
print('max ext tcp', scene.tcp()[0].round(3))
