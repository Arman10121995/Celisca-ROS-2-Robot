"""Change one setting of the PyBullet plant at a time and see whether a walking robot still creeps (no ROS).

Usage: creep_probe.py OUT.json ROBOT POLICY_DIR CASE...
"""
import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'r12-pybullet-clock-2027-01-01'))
import launch_gap_probe as launch  # noqa: E402

JointPDPlant = launch.JointPDPlant
ORIGINAL = JointPDPlant.__init__


def inertia_times(scale):
    def init(self, *args):
        ORIGINAL(self, *args)
        self.inertia = self.inertia * scale
    return init


def after(change):
    def init(self, sdk, robot, *args):
        ORIGINAL(self, sdk, robot, *args)
        change(sdk, robot)
    return init


def every_link(**values):
    def change(sdk, robot):
        for link in range(-1, sdk.getNumJoints(robot)):
            sdk.changeDynamics(robot, link, **values)
    return after(change)


CASES = {
    'base': (500, ORIGINAL),
    'hz1000': (1000, ORIGINAL),
    'hz2000': (2000, ORIGINAL),
    'inertia4': (500, inertia_times(4)),
    'nodamp': (500, every_link(linearDamping=0, angularDamping=0)),
    'spin': (500, every_link(spinningFriction=.01)),
    'anchor': (500, every_link(frictionAnchor=1)),
    'iters': (500, after(lambda sdk, robot: sdk.setPhysicsEngineParameter(numSolverIterations=200))),
    'slop': (500, after(lambda sdk, robot: sdk.setPhysicsEngineParameter(contactSlop=0.0))),
}


def main():
    out, robot, policy, *cases = sys.argv[1:]
    contract = launch.PolicyContract.load(policy)
    profile = launch.robot_profiles()[contract.source['profile']]
    source = os.path.join(launch.get_package_share_directory(profile['package']), profile['xacro'])
    urdf = launch._xacro_to_urdf(source)
    urdf = launch._absolutize_mesh_paths(
        launch._rewrite_package_uris(urdf, launch._package_map(urdf)), os.path.dirname(source))
    urdf = launch._strip_gazebo_tags(launch.bullet_source_mass(urdf)[0])
    results = []
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, f'{robot}.urdf')
        Path(path).write_text(urdf)
        for case in cases:
            rate, JointPDPlant.__init__ = CASES[case]
            for command in ((0, 0, 0), (0, 0, .7), (0, 0, -.7), (.4, 0, 0)):
                result = launch.run(contract, policy + '/policy.onnx', path, command, rate=rate)
                results.append(dict(result, case=case, rate_hz=rate, command=command))
                print(case, command, np.round(result['mean'], 3), result['most_lean_deg'], flush=True)
                Path(out).write_text(json.dumps(results, indent=1, default=float) + '\n')


main()
