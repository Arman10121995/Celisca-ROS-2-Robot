"""Offline: plan the full side-reach pick and place from the stow posture, as the node would."""
import sys, json, yaml
from pathlib import Path
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_mujoco.arm_pick_place import ArmSpec, ArmScene, Box, plan_pick_place
urdf = Path(sys.argv[1]).read_text()
mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='pick_place_robot')
config = yaml.safe_load(open(sys.argv[2]))['robots']['asset_hello_stretch3']['pick_place']
spec = ArmSpec.from_config(config)
stow = dict(joint_lift=.23, joint_arm_l3=0., joint_wrist_yaw=3.14, joint_wrist_pitch=-.4, joint_wrist_roll=0.)
seeds = [dict(stow)] + [dict(zip(spec.arm_joints, s)) for s in config.get('arm_seeds', ())]
pickup = Box('pickup_table', [-.02, -.40, .3], [1, 0, 0, 0], [.3, .14, .6])
place = Box('place_table', [-.02, -.58, .3], [1, 0, 0, 0], [.3, .14, .6])
floor = Box('ground_plane', [0, 0, -.05], [1, 0, 0, 0], [6, 6, .1], floor=True)
cube = Box('pickup_cube', [-.02, -.40, .62], [1, 0, 0, 0], [.04, .04, .04])
scene = ArmScene(mjcf, spec, [pickup, place, floor], cube, held={'joint_head_pan': 0., 'joint_head_tilt': 0.})
try:
    plan = plan_pick_place(scene, dict(stow), cube, place, approach=.1, lift=.1, seeds=seeds)
    for s in plan['stages']:
        last = (s.get('waypoints') or [None])[-1]
        print(' ', s['stage'], len(s.get('waypoints', [])), {k: round(v, 3) for k, v in (last or {}).items()}, s.get('fingers'))
except Exception as exc:
    print('FAILED', exc)
import mujoco
m = scene.model
for g in (38, 48):
    print(g, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g))
scene.set_joints(stow)
print('stow collisions', scene.collisions())
