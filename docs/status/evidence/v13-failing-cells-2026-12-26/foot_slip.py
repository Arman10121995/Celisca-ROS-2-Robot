#!/usr/bin/env python3
"""Measure how far loaded feet slide on flat ground under different MuJoCo contact settings.

    foot_slip.py OUT.json [--robots unitree_b2,unitree_a1,unitree_go2] [--starts 6] [--seconds 6]

The deployed policy walks on the trainer's flat floor, which is built by the same spawner
conversion as the lab. After every policy step the speed of each foot is taken at its contact
point, so rolling does not count as sliding. A foot counts when it carries more than 10 % of
the robot's weight. The lab's leg odometry runs on the same exact states, 50 times a second, so
its error here has no part from topics, clocks or sensors. Nothing here changes the lab's settings.
"""
import argparse, json, os
from pathlib import Path
import mujoco
import numpy as np
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract
from robot_lab_algorithms.leg_odometry import LegKinematics, LegOdometry, quaternion_matrix

COMMANDS = [(.5, 0, 0), (.4, 0, 0), (.4, 0, .4), (0, 0, .8)]
VARIANTS = {                    # foot friction (None = as shipped), elliptic cone, impratio, noslip iterations
    'as_shipped': (None, False, 1., 0),
    'foot_friction_1': (1., False, 1., 0),
    'impratio_10': (None, False, 10., 0),
    'elliptic': (None, True, 1., 0),
    'elliptic_impratio_10': (None, True, 10., 0),
    'noslip_10': (None, False, 1., 10),
    'friction_1_elliptic_impratio_10': (1., True, 10., 0),
    'friction_1_noslip_10': (1., False, 1., 10),
}


def kinematics(robot):
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_mujoco.mujoco_spawner import _xacro_to_urdf
    profile = lt.robot_profiles()[robot]
    return LegKinematics(_xacro_to_urdf(os.path.join(get_package_share_directory(profile['package']),
                                                     profile['xacro'])))


def foot_contacts(model, data, feet, floor_load):
    """[(foot, normal force, horizontal velocity of the contact point)] for the loaded feet."""
    loads, moments = {}, {}
    force, jacobian = np.zeros(6), np.zeros((3, model.nv))
    for c in range(data.ncon):
        contact = data.contact[c]
        pair = [int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2)]
        foot = next((b for b in pair if b in feet), None)
        if foot is None or 0 not in pair:
            continue
        mujoco.mj_contactForce(model, data, c, force)
        mujoco.mj_jac(model, data, jacobian, None, contact.pos, foot)
        loads[foot] = loads.get(foot, 0.) + force[0]
        moments[foot] = moments.get(foot, 0.) + force[0] * (jacobian @ data.qvel)[:2]
    return [(foot, load, moments[foot] / load) for foot, load in loads.items() if load > floor_load]


def measure(env, legs, contract, directory, variant, seconds, settle=2.):
    model, feet = env.model, {body: geoms for body, geoms, _, _ in lt._feet(env.model)}
    friction, elliptic, impratio, noslip = VARIANTS[variant]
    for geoms in feet.values():
        for g in geoms:
            model.geom_friction[g, 0] = env.shipped_friction[g] if friction is None else friction
    model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC if elliptic else mujoco.mjtCone.mjCONE_PYRAMIDAL
    model.opt.impratio, model.opt.noslip_iterations = impratio, noslip
    weight = float(model.body_mass.sum()) * 9.81
    data = mujoco.MjData(model)
    policies = [LeggedPolicy(contract, model_path=str(Path(directory) / 'policy.onnx')) for _ in range(env.num_envs)]
    rows = []
    for command in COMMANDS:
        env.rng = np.random.default_rng(5)          # the same starts for every command and variant
        env.reset_all()
        for policy in policies:
            policy.reset()
        alive, slowest, along, speeds = np.ones(env.num_envs, bool), [], [], []
        odometry = [LegOdometry(legs) for _ in policies]
        true_path, odometry_path, steps, joints = [], [], [], []
        for step in range(round(seconds / env.dt)):
            env.commands[:] = command
            qpos, qvel = env._split(env.state)
            for i, policy in enumerate(policies):
                policy.step(LeggedState(dict(zip(env.names, qpos[i, env.qpos_index])),
                                        dict(zip(env.names, qvel[i, env.qvel_index])),
                                        qpos[i, 3:7], qvel[i, 3:6]), command)
            _, _, done, _ = env.step(np.array([p.actions for p in policies]))
            alive &= ~done
            qpos, qvel = env._split(env.state)
            for i, o in enumerate(odometry):
                w, x, y, z = qpos[i, 3:7]
                o.update(step * env.dt, dict(zip(env.names, qpos[i, env.qpos_index])),
                         dict(zip(env.names, qvel[i, env.qvel_index])), quaternion_matrix(x, y, z, w), qvel[i, 3:6])
            joints.append((qpos[:, env.qpos_index], qvel[:, env.qvel_index]))
            true_path.append(qpos[:, :2].copy())
            odometry_path.append([(o.x, o.y) for o in odometry])
            if step * env.dt < settle:
                continue
            for i in np.flatnonzero(alive):
                mujoco.mj_setState(model, data, env.state[i], env.state_spec)
                mujoco.mj_forward(model, data)
                body = lt._quat_rotate_inverse(data.qpos[None, 3:7], data.qvel[None, :3])[0]
                speeds.append([body[0], body[1], data.qvel[5]])
                loaded = foot_contacts(model, data, feet, .1 * weight)
                if not loaded:
                    continue
                slowest.append(min(np.linalg.norm(v) for _, _, v in loaded))
                heading = data.qvel[:2] / max(np.linalg.norm(data.qvel[:2]), 1e-6)
                along.append(sum(f * (v @ heading) for _, f, v in loaded) / sum(f for _, f, _ in loaded))
        first = round(settle / env.dt)
        true, estimate = (np.diff(np.array(p)[first:], axis=0)[:, alive] for p in (true_path, odometry_path))
        error, length = estimate - true, np.linalg.norm(true, axis=2).sum(0)
        for i in range(error.shape[1]):             # error over 0.04 s, the step the lab recordings show
            steps.extend(np.linalg.norm(error[1:, i] + error[:-1, i], axis=1))
        drift = np.linalg.norm(error.sum(0), axis=1)
        q, speed = (np.array([j[k] for j in joints])[first:, alive] for k in (0, 1))
        change, ends = np.diff(q, axis=0) / env.dt, (speed[1:] + speed[:-1]) / 2
        rows.append(dict(command=command, falls=int((~alive).sum()), starts=env.num_envs,
                         mean_velocity=np.round(np.mean(speeds, 0), 3).tolist() if speeds else None,
                         slowest_foot_m_s={str(p): round(float(np.percentile(slowest, p)), 4)
                                           for p in (50, 75, 90, 99)} if slowest else None,
                         slide_along_travel_m_s=round(float(np.mean(along)), 4) if along else None,
                         # Joint speed between two samples against the mean of the two sampled speeds.
                         joint_speed_mismatch=round(float(np.sqrt(((change - ends) ** 2).mean() / (ends ** 2).mean())), 3),
                         odometry_drift_m=np.round(drift, 3).tolist(), path_m=np.round(length, 2).tolist(),
                         odometry_step_error_m={str(p): round(float(np.percentile(steps, p)), 4)
                                                for p in (50, 99, 100)} if steps else None))
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out')
    parser.add_argument('--robots', default='unitree_b2,unitree_a1,unitree_go2')
    parser.add_argument('--variants', default=','.join(VARIANTS))
    parser.add_argument('--starts', type=int, default=6)
    parser.add_argument('--seconds', type=float, default=6.)
    parser.add_argument('--threads', type=int, default=None)
    args = parser.parse_args()
    report = []
    for robot in args.robots.split(','):
        directory = lt.template_directory(robot)
        contract, legs = PolicyContract.load(directory), kinematics(robot)
        env = lt.LeggedTrainingEnv(robot, 'walk', args.starts, seed=11, episode_s=1e9, terrain='flat',
                                   threads=args.threads)
        env.shipped_friction = env.model.geom_friction[:, 0].copy()
        shipped = sorted({float(env.shipped_friction[g]) for _, geoms, _, _ in lt._feet(env.model) for g in geoms})
        for variant in args.variants.split(','):
            rows = measure(env, legs, contract, directory, variant, args.seconds)
            report.append(dict(robot=robot, policy=str(directory), shipped_foot_friction=shipped,
                               timestep_s=env.model.opt.timestep, variant=variant, rows=rows))
            print('==', robot, variant, 'shipped foot friction', shipped, flush=True)
            for row in rows:
                print('  ', row['command'], 'falls %d/%d' % (row['falls'], row['starts']), row['mean_velocity'],
                      'slowest', row['slowest_foot_m_s'], 'along', row['slide_along_travel_m_s'],
                      'odometry drift', row['odometry_drift_m'], 'of', row['path_m'],
                      'joint mismatch', row['joint_speed_mismatch'], 'step error', row['odometry_step_error_m'], flush=True)
            Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
