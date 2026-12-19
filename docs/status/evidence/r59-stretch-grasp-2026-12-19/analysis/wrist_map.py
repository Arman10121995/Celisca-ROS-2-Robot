import sys, yaml, numpy as np
from pathlib import Path
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_mujoco.arm_pick_place import ArmSpec, ArmScene, Box
urdf = Path(sys.argv[1]).read_text()
mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r')
spec = ArmSpec.from_config(yaml.safe_load(open(sys.argv[2]))['robots']['asset_hello_stretch3']['pick_place'])
scene = ArmScene(mjcf, spec, [], Box('c', [0, 0, -5], [1, 0, 0, 0], [.04]*3), held={})
yaws = np.round(np.arange(-1.75, 4.01, .25), 2); pitches = np.round(np.arange(-1.57, .57, .2), 2)
print('pitch\\yaw ' + ' '.join('%5.2f' % y for y in yaws))
for p in pitches:
    row = []
    for y in yaws:
        scene.set_joints(dict(joint_lift=1., joint_arm_l3=.1, joint_wrist_yaw=y, joint_wrist_pitch=p, joint_wrist_roll=0., joint_gripper_finger_right=0.))
        c = scene.collisions()
        row.append('  .  ' if not c else '%5.1f' % (1000*min(x[2] for x in c)))
    print('%5.2f     ' % p + ' '.join(row))
