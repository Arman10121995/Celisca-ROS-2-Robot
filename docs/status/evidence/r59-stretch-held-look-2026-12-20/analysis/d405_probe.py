"""Offline (2026-12-20): does the Stretch 3 gripper D405 see a held fetch_block's top face well enough for
estimate_primitive? usage: d405_probe.py <robot.urdf> <rgbd_boxes.yaml> <finger rad> <png dir> [--whole]
(--whole: the plain estimator, which also requires the whole block inside the image)."""
import json
import math
import sys

import numpy as np
import pybullet as p
import yaml
from scipy.spatial.transform import Rotation

from robot_lab_pybullet.pybullet_spawner import _render_rgbd
from robot_lab_utils.rgbd_boxes import bindings, estimate_primitive

HELD = '--whole' not in sys.argv

URDF = sys.argv[1]
BOXES = sys.argv[2]
cid = p.connect(p.DIRECT)
robot = p.loadURDF(URDF, useFixedBase=True, flags=p.URDF_USE_MATERIAL_COLORS_FROM_MTL)
names = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}


def set_joints(values):
    for n, v in values.items():
        p.resetJointState(robot, names[n], v)


def link_pose(name):
    s = p.getLinkState(robot, links[name], computeForwardKinematics=True)
    return np.array(s[4]), Rotation.from_quat(s[5]).as_matrix()


def tcp():
    pos, rot = link_pose('link_wrist_roll')
    return pos + rot @ np.array([0, 0, .251]), rot


best = None
for pitch in np.linspace(-1.57, .56, 44):
    for yaw in np.linspace(-1.75, 4., 60):
        set_joints({'joint_lift': .6, 'joint_wrist_yaw': yaw, 'joint_wrist_pitch': pitch, 'joint_wrist_roll': 0.})
        position, rotation = tcp()
        down = rotation[:, 2] @ np.array([0, 0, -1.])
        if best is None or down > best[0]:
            best = (down, yaw, pitch)
print('best down alignment', best)
_, yaw, pitch = best
binding = bindings(yaml.safe_load(open(BOXES)))['fetch_block']
camera = dict(width=424, height=240, horizontal_fov=math.radians(87.), near=.07, far=3.)
results = []
for finger in (float(sys.argv[3]) if len(sys.argv) > 3 and not sys.argv[3].startswith('-') else .1184,):
    for roll in (0., math.pi/2):
        set_joints({'joint_lift': .6, 'joint_wrist_yaw': yaw, 'joint_wrist_pitch': pitch, 'joint_wrist_roll': roll,
                    'joint_gripper_finger_right': finger, 'joint_gripper_finger_left': finger})
        position, rotation = tcp()
        for offset in ((0, 0, 0), (.007, 0, 0), (0, 0, -.02), (0, 0, -.035), (0, 0, -.05), (.007, 0, -.05), (0, .007, -.05),
                       (0, 0, -.065)):
            block = p.createMultiBody(0., p.createCollisionShape(p.GEOM_BOX, halfExtents=[.02, .02, .075]),
                                      p.createVisualShape(p.GEOM_BOX, halfExtents=[.02, .02, .075],
                                                          rgbaColor=[.85, .2, .15, 1]),
                                      basePosition=(position + np.array(offset)).tolist())
            cam_pos, cam_rot = link_pose('gripper_camera_color_frame')
            rgb, depth = _render_rgbd(cam_pos, Rotation.from_matrix(cam_rot).as_quat(), camera, client=cid)
            opt_pos, opt_rot = link_pose('gripper_camera_color_optical_frame')
            world = np.eye(4); world[:3, :3] = opt_rot; world[:3, 3] = opt_pos
            fx = (camera['width'] / 2) / math.tan(camera['horizontal_fov'] / 2)
            k = np.array([[fx, 0, camera['width'] / 2 - .5], [0, fx, camera['height'] / 2 - .5], [0, 0, 1]])
            row = dict(roll=roll, offset=offset, camera_to_block=float(np.linalg.norm(cam_pos - position)),
                       red_pixels=int(((rgb[:, :, 0] > 150) & (rgb[:, :, 1] < 90)).sum()))
            try:
                est = estimate_primitive(rgb, depth, k, np.zeros(5), world, binding, held=HELD)
                truth = position + np.array(offset)
                row.update(error_mm=round(1000 * float(np.linalg.norm(np.array(est['position']) - truth)), 2),
                           error_xyz_mm=[round(1000 * v, 2) for v in np.array(est['position']) - truth])
            except ValueError as exc:
                row['rejected'] = str(exc)
            import cv2
            cv2.imwrite(sys.argv[4] + '/roll%.2f_%s.png' % (roll, '_'.join('%g' % v for v in offset)), rgb[:, :, ::-1])
            results.append(row)
            p.removeBody(block)
print(json.dumps(results, indent=1))
