#!/usr/bin/env python3
"""Why does the G1 walk offline and hardly at all in the launch? Offline, no ROS.

    launch_gap_probe.py OUT.json POLICY_DIR [--command 0.4 0 0] [--case NAME ...]

walk_probe.py with one launch condition at a time: a long standstill before the
command, targets that arrive late, the two floors the launch has (Bullet's own
plane and the world's ground box at the same height), and the launch's clock: its stamps
are cut to whole nanoseconds, a third come out 1 ns short, and the policy's 20 ms timer
then skips that tick and fires twice at the next one. Speeds are body-frame means
over the last 6 s of an 8 s command, as in the walking screen.
"""
import argparse, json, math, os, tempfile
from pathlib import Path
import numpy as np
import pybullet as p
import pybullet_data
from ament_index_python.packages import get_package_share_directory
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract, mujoco_pd_config
from robot_lab_pybullet.joint_pd import JointPDPlant
from robot_lab_adapter.legged_training import _package_map, robot_profiles
from robot_lab_pybullet.pybullet_spawner import (_absolutize_mesh_paths, _cap_joint_damping, _rewrite_package_uris,
                                                 _strip_gazebo_tags, _xacro_to_urdf)
from robot_lab_utils.urdf_inertia import bullet_source_mass


CASES = dict(
    probe=dict(), still=dict(wait=30.), late_4ms=dict(late=.004), late_10ms=dict(late=.010), late_20ms=dict(late=.020),
    two_floors=dict(floors=2), short_stamps=dict(short=True),
    launch=dict(wait=30., late=.004, floors=2, short=True))


def run(contract, model, path, command, wait=1., late=0., floors=1, short=False, rate=500, seconds=8.):
    client = p.connect(p.DIRECT)
    try:
        dt = 1./rate
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
        bodies = [p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[30, 30, .5]), -1, [0, 0, -.5])]
        if floors == 2:
            bodies.insert(0, p.loadURDF('plane.urdf'))
        robot = p.loadURDF(path, [0, 0, 1.], flags=p.URDF_USE_INERTIA_FROM_FILE)
        for i in range(p.getNumJoints(robot)):
            p.setJointMotorControl2(robot, i, p.VELOCITY_CONTROL, force=0)
        _cap_joint_damping(robot, dt)
        plant = JointPDPlant(p, robot, mujoco_pd_config(contract), dt)
        plant.grip(bodies); plant.land(bodies)
        names = [p.getJointInfo(robot, i)[1].decode() for i in range(p.getNumJoints(robot))]
        policy, every = LeggedPolicy(contract, model_path=model), round(contract.policy_period*rate)
        queue, speeds, tilt, track, due, skipped = [], [], 0., [], 0, 0
        for step in range(round((wait+seconds)*rate)):
            now = step*dt
            if step % every == 0:
                position, q = p.getBasePositionAndOrientation(robot)
                linear, angular = p.getBaseVelocity(robot)
                R = np.array(p.getMatrixFromQuaternion(q)).reshape(3, 3)
                v, w = R.T@np.array(linear), R.T@np.array(angular)
                states = p.getJointStates(robot, range(len(names)))
                due += 1
                if short and int((now-int(now))*1e9)+int(now)*10**9 < round(step*dt*1e9):
                    skipped += 1
                else:
                    state = LeggedState({n: s[0] for n, s in zip(names, states)}, {n: s[1] for n, s in zip(names, states)},
                                        (q[3], q[0], q[1], q[2]), w)
                    while due:
                        targets = policy.step(state, command if now >= wait else (0., 0., 0.))
                        due -= 1
                    order = {n: i for i, n in enumerate(targets.names)}
                    queue.append((now+late, [(targets.position if mode == 'position' else targets.velocity)[order[n]]
                                             for n, mode in zip(plant.command.names, plant.command.mode)]))
                tilt = max(tilt, math.degrees(math.acos(max(-1., min(1., R[2, 2])))))
                if now >= wait+2.:
                    speeds.append([v[0], v[1], w[2]])
                if now >= wait:
                    track.append(position[:2])
            while queue and queue[0][0] <= now+1e-9:
                assert plant.command.receive(queue.pop(0)[1], now)
            plant.step(now)
            p.stepSimulation()
        track = np.array(track)
        return dict(mean=[round(float(x), 3) for x in np.mean(speeds, axis=0)],
                    travel_m=round(float(np.hypot(*(track[-1]-track[0]))), 3),
                    path_m=round(float(np.sum(np.hypot(*np.diff(track, axis=0).T))), 3), most_lean_deg=round(tilt, 1),
                    skipped_ticks=round(skipped*every/((wait+seconds)*rate), 3))
    finally:
        p.disconnect(client)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('policy')
    parser.add_argument('--command', type=float, nargs=3, default=(.4, 0., 0.))
    parser.add_argument('--case', nargs='*', default=list(CASES))
    args = parser.parse_args()
    contract = PolicyContract.load(args.policy)
    profile = robot_profiles()[contract.source['profile']]
    source = os.path.join(get_package_share_directory(profile['package']), profile['xacro'])
    urdf = _xacro_to_urdf(source)
    urdf = _absolutize_mesh_paths(_rewrite_package_uris(urdf, _package_map(urdf)), os.path.dirname(source))
    urdf = _strip_gazebo_tags(bullet_source_mass(urdf)[0])
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', dir=os.path.dirname(args.out) or '.', delete=False) as f:
        f.write(urdf)
    report = {}
    try:
        for name in args.case:
            report[name] = run(contract, str(Path(args.policy)/'policy.onnx'), f.name, tuple(args.command), **CASES[name])
            print(name, report[name], flush=True)
            Path(args.out).write_text(json.dumps(report, indent=1)+'\n')
    finally:
        os.unlink(f.name)
