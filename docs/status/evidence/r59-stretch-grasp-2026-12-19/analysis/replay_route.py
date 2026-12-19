"""Densify the planned above_object route and check PyBullet distances of the fingers to the tables, cube and robot."""
import sys, yaml, json
from pathlib import Path
import pybullet as p
from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_mujoco.arm_pick_place import ArmSpec, ArmScene, Box, plan_pick, synchronised
urdf_path = sys.argv[1]
urdf = Path(urdf_path).read_text()
mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r')
spec = ArmSpec.from_config(yaml.safe_load(open(sys.argv[2]))['robots']['asset_hello_stretch3']['pick_place'])
stow = dict(joint_lift=.23, joint_arm_l3=0., joint_wrist_yaw=3.14, joint_wrist_pitch=-.4, joint_wrist_roll=0.)
pickup = Box('pickup_table', [-.02, -.40, .3], [1, 0, 0, 0], [.3, .14, .6])
place = Box('place_table', [-.02, -.58, .3], [1, 0, 0, 0], [.3, .14, .6])
cube = Box('pickup_cube', [-.02, -.40, .62], [1, 0, 0, 0], [.04, .04, .04])
scene = ArmScene(mjcf, spec, [pickup, place], cube, held={})
plan = plan_pick(scene, dict(stow), cube, seeds=[dict(stow)])
stage = next(s for s in plan['stages'] if s['stage'] == 'above_object')
targets = synchronised(stage['waypoints'], dict(stow), .2, .05)
print('route waypoints', [{k: round(v, 3) for k, v in w.items()} for w in stage['waypoints']], 'dense', len(targets))
p.connect(p.DIRECT)
robot = p.loadURDF(urdf_path, useFixedBase=True, flags=p.URDF_USE_IMPLICIT_CYLINDER)
J = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
L = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
boxes = {}
for b in (pickup, place, cube):
    boxes[b.name] = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[s/2 for s in b.size]), basePosition=b.position)
coupled = dict(joint_arm_l2='joint_arm_l3', joint_arm_l1='joint_arm_l3', joint_arm_l0='joint_arm_l3', joint_gripper_finger_left='joint_gripper_finger_right')
worst = {}
for k, t in enumerate(targets):
    q = dict(t, joint_gripper_finger_right=.3)
    for f, l in coupled.items(): q[f] = q[l]
    for n, v in q.items(): p.resetJointState(robot, J[n], v)
    p.performCollisionDetection()
    for link in ('link_gripper_finger_right', 'link_gripper_finger_left', 'link_gripper_fingertip_right', 'link_gripper_fingertip_left'):
        for name, body in boxes.items():
            pts = p.getClosestPoints(robot, body, .05, L[link], -1)
            if pts:
                d = min(x[8] for x in pts)
                if d < worst.get((link, name), (1, 0))[0]: worst[(link, name)] = (round(d, 4), k)
        for other in ('base_link', 'link_mast', 'link_lift', 'link_arm_l4', 'link_arm_l3', 'link_arm_l0', 'link_wrist_yaw', 'link_head_pan', 'link_head_tilt'):
            if other not in L and other != 'base_link': continue
            pts = p.getClosestPoints(robot, robot, .05, L[link], -1 if other == 'base_link' else L[other])
            if pts:
                d = min(x[8] for x in pts)
                if d < worst.get((link, other), (1, 0))[0]: worst[(link, other)] = (round(d, 4), k)
for key, v in sorted(worst.items(), key=lambda kv: kv[1][0]): print(key, v, {n: round(x, 3) for n, x in targets[v[1]].items()})
