#!/usr/bin/env python3
"""Do the deployed walking policies walk on Bullet? Offline, no ROS.

    walk_probe.py OUT.json POLICY_DIR... [--rates 200,500] [--slopes 0]

The robot's own URDF, the deployed policy code (LeggedPolicy) and JointPDPlant.
Every command runs 6 s from standing; reported are the mean body-frame speed over
the last 4 s, the lowest body height and whether the robot tipped past 60 degrees.
A slope tilts a flat floor; the robot faces uphill.
"""
import argparse, json, math, os, tempfile, time
from pathlib import Path
import numpy as np
import pybullet as p
from ament_index_python.packages import get_package_share_directory
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract, mujoco_pd_config
from robot_lab_pybullet.joint_pd import JointPDPlant
from robot_lab_adapter.legged_training import _package_map, robot_profiles
from robot_lab_pybullet.pybullet_spawner import (_absolutize_mesh_paths, _cap_joint_damping, _rewrite_package_uris,
                                                 _strip_gazebo_tags, _xacro_to_urdf)
from robot_lab_utils.urdf_inertia import bullet_source_mass

COMMANDS = [(0, 0, 0), (.4, 0, 0), (.6, 0, 0), (-.3, 0, 0), (0, .3, 0), (0, 0, .5), (.4, 0, .4)]


def run(contract, model, path, command, rate, slope, friction):
    client = p.connect(p.DIRECT)
    try:
        dt = 1./rate
        p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
        pitch = -math.radians(slope)
        floor = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[30, 30, .5]), -1,
                                  [-.5*math.sin(pitch), 0, -.5*math.cos(pitch)],
                                  p.getQuaternionFromEuler([0, pitch, 0]))
        p.changeDynamics(floor, -1, lateralFriction=friction)
        robot = p.loadURDF(path, [0, 0, 1.], p.getQuaternionFromEuler([0, pitch, 0]),
                           flags=p.URDF_USE_INERTIA_FROM_FILE)
        links = {p.getJointInfo(robot, i)[12].decode(): i for i in range(p.getNumJoints(robot))}
        links[p.getBodyInfo(robot)[0].decode()] = -1
        for index in links.values():
            p.changeDynamics(robot, index, lateralFriction=1.)
        for i in range(p.getNumJoints(robot)):
            p.setJointMotorControl2(robot, i, p.VELOCITY_CONTROL, force=0)
        _cap_joint_damping(robot, dt)
        plant = JointPDPlant(p, robot, mujoco_pd_config(contract), dt)
        base = np.array(p.getBasePositionAndOrientation(robot)[0])
        # Lower the robot until the lowest foot touches the (possibly tilted) floor.
        p.performCollisionDetection()
        gap = min([c[8] for c in p.getClosestPoints(robot, floor, 3.)] or [0.])
        base[2] -= (gap-.002)/math.cos(pitch)
        p.resetBasePositionAndOrientation(robot, base, p.getQuaternionFromEuler([0, pitch, 0]))
        names = [p.getJointInfo(robot, i)[1].decode() for i in range(p.getNumJoints(robot))]
        policy = LeggedPolicy(contract, model_path=model)
        every = round(contract.policy_period*rate)
        speeds, low, tilt, now, fell = [], 9., 0., 0., None
        start = time.perf_counter()
        for step in range(round(7.*rate)):
            if step % every == 0:
                position, q = p.getBasePositionAndOrientation(robot)
                linear, angular = p.getBaseVelocity(robot)
                R = np.array(p.getMatrixFromQuaternion(q)).reshape(3, 3)
                v, w = R.T@np.array(linear), R.T@np.array(angular)
                states = p.getJointStates(robot, range(len(names)))
                asked = command if now > 1. else (0., 0., 0.)
                targets = policy.step(LeggedState({n: s[0] for n, s in zip(names, states)},
                                                  {n: s[1] for n, s in zip(names, states)},
                                                  (q[3], q[0], q[1], q[2]), w), asked)
                order = {n: i for i, n in enumerate(targets.names)}
                value = [(targets.position if mode == 'position' else targets.velocity)[order[n]]
                         for n, mode in zip(plant.command.names, plant.command.mode)]
                assert plant.command.receive(value, now)
                lean = math.degrees(math.acos(max(-1., min(1., R[2, 2]))))-abs(slope)
                normal = position[2]*math.cos(pitch)+position[0]*math.sin(pitch)
                tilt, low = max(tilt, lean), min(low, normal)
                if lean > 60. and fell is None:
                    fell = round(now, 2)
                    break
                if now > 3.:
                    speeds.append([v[0], v[1], w[2]])
            plant.step(now)
            p.stepSimulation(); now += dt
        return dict(command=command, mean=[round(float(x), 3) for x in np.mean(speeds, axis=0)] if speeds else None,
                    lowest_m=round(low, 3), most_lean_deg=round(tilt, 1), fell_s=fell,
                    realtime=round(now/(time.perf_counter()-start), 2))
    finally:
        p.disconnect(client)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('policies', nargs='+')
    parser.add_argument('--rates', default='200,500'); parser.add_argument('--slopes', default='0')
    parser.add_argument('--friction', type=float, default=1.)
    parser.add_argument('--turns', default='', help='only turn on the spot, at these rates in rad/s')
    args = parser.parse_args()
    commands = [(0, 0, float(w)) for w in args.turns.split(',') if w] or COMMANDS
    report = []
    for directory in args.policies:
        contract = PolicyContract.load(directory)
        profile = robot_profiles()[contract.source['profile']]
        source = os.path.join(get_package_share_directory(profile['package']), profile['xacro'])
        urdf = _xacro_to_urdf(source)
        urdf = _absolutize_mesh_paths(_rewrite_package_uris(urdf, _package_map(urdf)), os.path.dirname(source))
        urdf = _strip_gazebo_tags(bullet_source_mass(urdf)[0])
        with tempfile.NamedTemporaryFile('w', suffix='.urdf', dir=os.path.dirname(args.out) or '.', delete=False) as f:
            f.write(urdf)
        try:
            for rate in map(int, args.rates.split(',')):
                for slope in map(float, args.slopes.split(',')):
                    print('==', Path(directory).name, rate, 'Hz', slope, 'deg', flush=True)
                    for command in commands:
                        row = run(contract, str(Path(directory)/'policy.onnx'), f.name, command, rate, slope, args.friction)
                        report.append(dict(row, policy=Path(directory).name, rate_hz=rate, slope_deg=slope)); print('  ', row, flush=True)
        finally:
            os.unlink(f.name)
        Path(args.out).write_text(json.dumps(report, indent=1)+'\n')
