"""Compute support moments from the mounted F100's measured URDF pose."""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from robot_lab_utils.myagv_pro630 import _origin_matrix


class ArmGravity:
    def __init__(self, urdf, arm_joints):
        robot = ET.fromstring(urdf)
        children = {}
        masses = {}
        for joint in robot.findall('joint'):
            children.setdefault(joint.find('parent').get('link'), []).append(joint)
        for link in robot.findall('link'):
            mass = link.find('inertial/mass')
            if mass is not None:
                center = _origin_matrix(link.find('inertial/origin'))[:3, 3]
                masses[link.get('name')] = float(mass.get('value')), center

        # The odometry publisher reports the base_footprint frame.
        self.root = 'base_footprint'
        self.arm_joints = set(arm_joints)
        self.links = []
        pending = [self.root]
        while pending:
            parent = pending.pop()
            for joint in children.get(parent, ()):
                name = joint.get('name')
                child = joint.find('child').get('link')
                kind = joint.get('type')
                axis_node = joint.find('axis')
                axis = np.fromstring(axis_node.get('xyz', '1 0 0') if axis_node is not None else '1 0 0', sep=' ')
                axis /= np.linalg.norm(axis)
                mass, center = masses.get(child, (0., np.zeros(3)))
                self.links.append((name, parent, child, kind, _origin_matrix(joint.find('origin')), axis, mass, center))
                pending.append(child)
        if not self.arm_joints <= {name for name, _, _, kind, *_ in self.links if kind == 'revolute'}:
            raise ValueError('F100 gravity support needs the measured arm joints below base_footprint')
        used_links = set()
        for name, parent, child, *_ in self.links:
            if name in self.arm_joints or parent in used_links:
                used_links.add(child)
        for _, parent, child, *_ in reversed(self.links):
            if child in used_links:
                used_links.add(parent)
        self.links = [link for link in self.links if link[2] in used_links]

    def torques(self, positions, orientation_xyzw):
        """Return the moments needed to hold the arm up at this measured configuration."""
        up = Rotation.from_quat(orientation_xyzw).inv().apply([0., 0., 9.81])
        frames = {self.root: np.eye(4)}
        masses, moments, joint_frames = {}, {}, {}
        for name, parent, child, kind, origin, axis, mass, center in self.links:
            frame = frames[parent] @ origin
            if name in self.arm_joints:
                joint_frames[name] = frame[:3, 3].copy(), frame[:3, :3] @ axis
            value = positions.get(name, 0.)
            if kind in ('revolute', 'continuous'):
                frame[:3, :3] = frame[:3, :3] @ Rotation.from_rotvec(axis * value).as_matrix()
            elif kind == 'prismatic':
                frame[:3, 3] += frame[:3, :3] @ axis * value
            frames[child] = frame
            masses[child] = mass
            moments[child] = mass * (frame[:3, 3] + frame[:3, :3] @ center)

        torques = {}
        for name, parent, child, *_ in reversed(self.links):
            mass, moment = masses[child], moments[child]
            if name in joint_frames:
                point, axis = joint_frames[name]
                torques[name] = float(axis @ np.cross(moment - mass * point, up))
            masses[parent] = masses.get(parent, 0.) + mass
            moments[parent] = moments.get(parent, np.zeros(3)) + moment
        return torques
