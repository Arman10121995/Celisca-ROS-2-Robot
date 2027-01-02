#!/usr/bin/env python3
"""The real walking controller with its get-up hand-over against the lab's MuJoCo scene, stepped by hand.

    probe.py go2|g1 PLACE[,PLACE...] FALLS [--first SEED] [--retry-s S] [--pose fixed|mirror|noise] [--noise RAD]
             [--pose-first] [--verbose]

Places: open (flat floor), wall, corner and block (nav_obstacle), stairs (terrain_stairs: 18 cm steps, 1.1 m treads),
slope (10 degrees and more on generated_hills_legged).
Each fall starts in a random attitude just clear of the floor and of the wall or block, which it touches as it drops.
--pose: the retry pose as it is, mirrored at every second retry, or with noise (--noise, 0.4 rad) drawn for each retry.
--pose-first: the pose is also taken before the first attempt, once the robot lies still.
"up" means the walking policy has had the robot back for 4 s, upright and at standing height above what it stands on.
Contacts, step and gains are those of the launch. One thread.
"""
import argparse
import math
import os
from types import SimpleNamespace as NS

import mujoco
import numpy as np
import onnxruntime
import rclpy
from ament_index_python.packages import get_package_share_directory
from robot_lab_adapter import legged_policy_controller
from robot_lab_adapter.legged_policy_controller import LeggedPolicyController
from robot_lab_adapter.legged_training import _package_map, mujoco_pd_config, robot_profiles
from robot_lab_mujoco.joint_pd import JointPDCommand
from robot_lab_mujoco.mujoco_spawner import (MuJoCoSpawner, _build_mjcf_from_urdf, _feet_on_heightfields,
                                              _xacro_to_urdf)

# profile, walking policy, get-up policy, standing height (m), half length of the body (m)
ROBOTS = dict(go2=('unitree_go2', 'go2_moe_cts', 'go2_get_up', .32, .35),
              g1=('unitree_g1_29dof', 'g1_robomimic_locomotion', 'g1_get_up', .77, .65))
STATE_EVERY, STATE_DELAY = 10, 4    # physics steps between two joint states, and from a state to its arrival
LIMIT_S, HOLD_S = 40., 4.
HILLS = '/workspace/molar/robot_lab_runtime/terrain/generated_hills_legged/mjcf/generated_hills_legged.xml'


def place(name, half, rng):
    """World, start x and y, and the direction that leads away from the obstacle."""
    if name == 'open':
        return 'nav_empty', 0., -3., None
    if name == 'wall':                                  # its face is at y = -8.5
        return 'nav_obstacle', rng.uniform(-3., 3.), -8.5 + rng.uniform(.1, half), (0., 1.)
    if name == 'corner':
        return ('nav_obstacle', *(-8.5 + rng.uniform(.1, half, 2)), (math.sqrt(.5), math.sqrt(.5)))
    if name == 'block':                                 # the 1 m block at (2.5, 2.5)
        return 'nav_obstacle', 2. - rng.uniform(.1, half), rng.uniform(2.1, 2.9), (-1., 0.)
    if name == 'slope':                                 # main() moves it to a steep place
        return HILLS, 0., 0., None
    return 'terrain_stairs', rng.uniform(-7.2, -1.2), -4. + rng.uniform(-.25, .25), None


def scene(world, robot, contract):
    profile = robot_profiles()[robot]
    source = os.path.join(get_package_share_directory(profile['package']), profile['xacro'])
    urdf = _xacro_to_urdf(source)
    xml = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name=robot, base_dir=os.path.dirname(source))
    xml = JointPDCommand(mujoco_pd_config(contract)).add_actuators(xml, .01)
    model = mujoco.MjModel.from_xml_string(
        MuJoCoSpawner._merge_mjcf(world if world == HILLS else f'src/robot_lab_maps/mjcf/{world}.xml', xml))
    model.opt.integrator, model.opt.cone, model.opt.impratio = mujoco.mjtIntegrator.mjINT_IMPLICITFAST, 1, 10.
    _feet_on_heightfields(model)
    return model


def ground(model, data, x, y):
    return 20. - mujoco.mj_ray(model, data, np.array([x, y, 20.]), np.array([0., 0., -1.]), None, 1, -1,
                               np.zeros(1, np.int32))


def grade_deg(model, data, x, y, step=.25):
    return math.degrees(math.atan(math.hypot(
        ground(model, data, x + step, y) - ground(model, data, x - step, y),
        ground(model, data, x, y + step) - ground(model, data, x, y - step)) / (2 * step)))


def world_contacts(model, data):
    body = model.geom_bodyid
    return [c for c in data.contact[:data.ncon] if (body[c.geom1] == 0) != (body[c.geom2] == 0)]


def mirrored(names, position):
    """The same pose seen in a mirror: left and right change places, roll and yaw change sign."""
    value = dict(zip(names, position))
    other = {n: n.replace('left', '#').replace('right', 'left').replace('#', 'right') for n in names}
    return np.array([value[other[n]] * (-1 if 'roll' in n or 'yaw' in n else 1) for n in names])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('robot', choices=ROBOTS)
    parser.add_argument('places')
    parser.add_argument('falls', type=int)
    parser.add_argument('--first', type=int, default=0)
    parser.add_argument('--retry-s', type=float, default=5.)
    parser.add_argument('--pose', choices=('fixed', 'mirror', 'noise'), default='fixed')
    parser.add_argument('--noise', type=float, default=.4)
    parser.add_argument('--pose-first', action='store_true')
    parser.add_argument('--verbose', action='store_true')
    args = parser.parse_args()
    profile, walk, get_up, stand, half = ROBOTS[args.robot]
    clock, sent, models = [0.], {}, {}
    session = onnxruntime.InferenceSession

    def one_thread(path, *_, **__):                     # onnxruntime otherwise takes cores it was not given
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        return session(path, options, providers=['CPUExecutionProvider'])
    onnxruntime.InferenceSession = one_thread
    LeggedPolicyController.now = lambda self: clock[0]
    rclpy.init(args=['--ros-args', '--log-level', 'error', '-p', f'policy:={walk}', '-p', f'recovery_policy:={get_up}',
                     '-p', f'get_up_retry_s:={args.retry_s}'])
    node = LeggedPolicyController()
    retry_pose, pose_rng = legged_policy_controller.retry_pose_targets, [None]

    def changed_pose(policy):
        targets = retry_pose(policy)
        retry = sum(s['to'] == 'retry' for s in node.switches)
        if args.pose == 'mirror' and retry % 2 == 0:
            targets.position = mirrored(targets.names, targets.position)
        elif args.pose == 'noise':
            seed = np.random.default_rng([pose_rng[0], retry])
            targets.position = targets.position + seed.normal(0, args.noise, len(targets.names))
        return targets
    legged_policy_controller.retry_pose_targets = changed_pose
    settle = LeggedPolicyController.settle

    def settle_and_pose(self, now, gyro):
        settle(self, now, gyro)
        if args.pose_first and self.settle_since is None:
            self.pose_until = now + .8
    LeggedPolicyController.settle = settle_and_pose
    contract, names = node.contract, node.policy.names

    for where in args.places.split(','):
        up = on_stairs = up_on_stairs = 0
        for seed in range(args.first, args.first + args.falls):
            rng = np.random.default_rng(seed)
            pose_rng[0] = seed
            world, x, y, away = place(where, half, rng)
            if world not in models:
                models[world] = scene(world, profile, contract)
            m = models[world]
            d = mujoco.MjData(m)
            joints = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
            actuators = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n + '_pd') for n in names]
            assert min(joints + actuators) >= 0
            qi, vi = m.jnt_qposadr[joints], m.jnt_dofadr[joints]

            def apply(targets):
                i = [targets.names.index(n) for n in names]
                kp, kd = np.array(targets.kp, float)[i], np.array(targets.kd, float)[i]
                sent['ctrl'] = np.array(targets.position, float)[i]
                m.actuator_gainprm[actuators, 0], m.actuator_biasprm[actuators, 1] = kp, -kp
                m.actuator_biasprm[actuators, 2] = -kd
            node.publish = apply
            node.publish_recovery = lambda: apply(node.recovery_targets)

            clock[0] = 0.
            node.policy.reset(), node.recovery.reset()
            node.recovering, node.switches, node.state = False, [], 'waiting_for_state'
            node.joints = node.imu = node.command_time = None
            node.settle_since = node.still_since = node.upright_since = node.pose_until = None
            quaternion = rng.normal(size=4)             # any attitude that is a fall
            quaternion /= np.linalg.norm(quaternion)
            while 1 - 2 * (quaternion[1]**2 + quaternion[2]**2) > .5:
                quaternion = rng.normal(size=4)
                quaternion /= np.linalg.norm(quaternion)
            d.qpos[:3] = (30., 30., 5.)
            mujoco.mj_forward(m, d)                     # out of the rays' way
            while where == 'slope' and grade_deg(m, d, x, y) < 10:
                x, y = rng.uniform(-15, 15, 2)
            d.qpos[:7] = (x, y, ground(m, d, x, y) + .1, *quaternion)
            d.qpos[qi] = contract.default_dof_pos + rng.normal(0, .15, len(names))
            mujoco.mj_forward(m, d)
            for _ in range(400):                        # a link that starts inside something stays caught in it
                deep = [c for c in world_contacts(m, d) if c.dist < 0]
                if not deep:
                    break
                if away and any(abs(c.frame[2]) < .7 for c in deep):
                    d.qpos[:2] += .01 * np.array(away)
                if any(abs(c.frame[2]) >= .7 for c in deep) or not away:
                    d.qpos[2] += .01
                mujoco.mj_forward(m, d)
            assert not deep
            apply(node.policy.targets())
            late, touched, steps = [], 0, round(.02 / m.opt.timestep)
            for k in range(int(LIMIT_S / m.opt.timestep)):
                clock[0] = k * m.opt.timestep
                if k % STATE_EVERY == 0:
                    late.append((k + STATE_DELAY, d.qpos.copy(), d.qvel.copy()))
                if late and late[0][0] <= k:
                    _, q, v = late.pop(0)
                    node.on_joints(NS(name=names, position=list(q[qi]), velocity=list(v[vi])))
                    node.on_imu(NS(orientation=NS(w=q[3], x=q[4], y=q[5], z=q[6]),
                                   angular_velocity=NS(x=v[3], y=v[4], z=v[5])))
                if k % steps == 0:
                    node.tick()
                if node.switches and node.switches[-1]['to'] == 'main' and clock[0] > node.switches[-1]['t'] + HOLD_S:
                    break
                d.ctrl[actuators] = sent['ctrl']
                mujoco.mj_step(m, d)
                if k % steps == 0:
                    touched += any(abs(c.frame[2]) < .7 for c in world_contacts(m, d))
            contacts = world_contacts(m, d)
            support = np.mean([c.pos[2] for c in contacts]) if contacts else 0.
            upright = 1 - 2 * (d.qpos[4]**2 + d.qpos[5]**2)
            done = bool(node.switches) and node.switches[-1]['to'] == 'main' and upright > .9 \
                and d.qpos[2] - support > .8 * stand
            up += done
            on_stairs += support > .1
            up_on_stairs += done and support > .1
            retries = sum(s['to'] == 'retry' for s in node.switches)
            deepest = -1000 * min([c.dist for c in contacts] or [0.])
            print('%-6s %2d %-4s retries %d, %4.1f s, side contact %3.0f %%, end (%.2f, %.2f) on %.2f m, '
                  'trunk %.2f m above, body z %.2f, deepest contact %.0f mm'
                  % (where, seed, 'up' if done else 'DOWN', retries, clock[0], 100 * touched * steps / max(k, 1),
                     *d.qpos[:2], support, d.qpos[2] - support, upright, deepest), flush=True)
            if args.verbose:
                print('   ', node.switches, node.state, node.reason)
        note = ', of them on the steps %d of %d' % (up_on_stairs, on_stairs) if where == 'stairs' else ''
        print('%s %s: %d of %d up%s' % (args.robot, where, up, args.falls, note), flush=True)


if __name__ == '__main__':
    main()
