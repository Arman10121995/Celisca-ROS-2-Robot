"""Fingertip gap of the Stretch 3 SG3 as a function of the finger angle (left follows right, multiplier 1)."""
import sys, json
import pybullet as p
urdf = sys.argv[1]
p.connect(p.DIRECT)
robot = p.loadURDF(urdf, useFixedBase=True, flags=p.URDF_USE_IMPLICIT_CYLINDER)
index = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
link = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
rows = []
for k in range(-12, 13):
    q = k*.05
    p.resetJointState(robot, index['joint_gripper_finger_right'], q)
    p.resetJointState(robot, index['joint_gripper_finger_left'], q)
    p.performCollisionDetection()
    gap = {}
    for a, b in (('link_gripper_fingertip_right', 'link_gripper_fingertip_left'),
                 ('link_gripper_finger_right', 'link_gripper_finger_left')):
        pts = p.getClosestPoints(robot, robot, 1., link[a], link[b])
        gap[a.split('_')[2]] = min(pt[8] for pt in pts) if pts else None
    tip_r = p.getLinkState(robot, link['link_gripper_fingertip_right'])[4]
    tip_l = p.getLinkState(robot, link['link_gripper_fingertip_left'])[4]
    dist = sum((x-y)**2 for x, y in zip(tip_r, tip_l))**.5
    rows.append(dict(q=round(q, 3), tip_gap_m=round(gap['fingertip'], 4), finger_gap_m=round(gap['finger'], 4), tip_frames_m=round(dist, 4)))
    print(rows[-1])
json.dump(rows, open(sys.argv[2], 'w'), indent=1)
