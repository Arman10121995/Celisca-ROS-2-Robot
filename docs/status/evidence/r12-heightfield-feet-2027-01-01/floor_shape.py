#!/usr/bin/env python3
"""Walk one policy up, down and across a uniform slope whose ground is an inclined
plane or a MuJoCo heightfield of the same surface.

    floor_shape.py OUT.json ROBOT POLICY_DIR [--slope 15] [--robots 12] [--cases plane,field,...] [--deployed]

A plane has no inner edges, so it is the reference. Per case and command: falls, the
share of the command achieved and the trunk height over the last 4 of 6 s, how deep the
feet sit in the ground, and the share of foot contacts that push more than 45 degrees
away from the true ground normal. One thread, sticking contacts as in the launch.
--deployed runs the policy through legged_policy.LeggedPolicy, for policies whose
observations are not the trainer's.
"""
import argparse, dataclasses, json, math
from pathlib import Path
import mujoco
import numpy as np
import onnxruntime as ort
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract

COMMANDS = [(.4, 0, 0), (0, 0, .8), (.4, 0, .4)]
# name: ground, heightfield cell (m), physics step (s), contact time constant (s), height step (m)
CASES = {
    'plane': ('plane', .1, .005, .02, 0),
    'field': ('field', .1, .005, .02, 0),
    'plane 2 ms': ('plane', .1, .002, .02, 0),
    'field 2 ms': ('field', .1, .002, .02, 0),
    'field stiff': ('field', .1, .005, .01, 0),
    'field 2 ms stiff': ('field', .1, .002, .004, 0),
    'field coarse 2 ms': ('field', .3125, .002, .02, 2 / 255),
    'field coarse 2 ms stiff': ('field', .3125, .002, .004, 2 / 255),
    # as before, with MuJoCo's older collision routine (MPR) instead of its native one
    'field mpr': ('field', .1, .005, .02, 0),
    'field 2 ms mpr': ('field', .1, .002, .02, 0),
    'field coarse 2 ms mpr': ('field', .3125, .002, .02, 2 / 255),
}


def environment(robot, slope, robots, case):
    ground, cell, step, solref, quantum = CASES[case]
    lt.TERRAIN_RESOLUTION_M = cell
    lt.SLOPE_HALF_RELIEF_M = 8.0
    lt.SLOPE_START_MARGIN_M = 13.0                      # everyone starts on the slope
    axis = np.linspace(-lt.TERRAIN_HALF_SIZE_M, lt.TERRAIN_HALF_SIZE_M, int(round(2 * lt.TERRAIN_HALF_SIZE_M / cell)) + 1)
    surface = np.repeat((axis * math.tan(math.radians(slope)))[:, None], len(axis), axis=1)
    if quantum:
        surface = np.round(surface / quantum) * quantum
    lt.slopes_terrain_heights = lambda *a, **k: surface
    load = lt.PolicyContract.load

    class Contract:
        @staticmethod
        def load(directory):
            c = load(directory)
            return dataclasses.replace(c, dt=step, decimation=int(round(c.dt * c.decimation / step)))
    lt.PolicyContract = Contract
    try:
        contract = Contract.load(lt.template_directory(robot))
        xml = lt.build_model_xml(robot, contract, terrain='slopes', roughness=.03)
        angle = math.radians(slope) / 2                 # the surface rises along x
        xml = xml.replace('</worldbody>', '<geom name="reference_plane" type="plane" size="100 100 0.1" '
                          'quat="%.9f 0 %.9f 0" friction="1 0.005 0.0001"/></worldbody>' % (math.cos(angle), -math.sin(angle)), 1)
        env = lt.LeggedTrainingEnv(robot, 'walk', robots, threads=1, episode_s=1e9, seed=11, slope_deg=slope,
                                   sticking_contacts=True, terrain='slopes', model_xml=xml)
    finally:
        lt.PolicyContract = type('PolicyContract', (), dict(load=staticmethod(load)))
    m = env.model
    field, plane = (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ('training_floor', 'reference_plane'))
    off, on = (field, plane) if ground == 'plane' else (plane, field)
    m.geom_contype[off] = m.geom_conaffinity[off] = 0
    native = int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)     # the trainer sets it since this measurement
    m.opt.disableflags = m.opt.disableflags | native if case.endswith('mpr') else m.opt.disableflags & ~native
    m.geom_solref[on] = (solref, 1)
    m.geom_priority[on] = 1                             # its stiffness counts, not the mean with the foot's
    m.geom_friction[on, 0] = .6                         # priority also takes the friction: the foot's, as without it
    return env, on


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('robot'); parser.add_argument('policy')
    parser.add_argument('--slope', type=float, default=15.); parser.add_argument('--robots', type=int, default=12)
    parser.add_argument('--cases', default=','.join(CASES)); parser.add_argument('--deployed', action='store_true')
    args = parser.parse_args()
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    net = ort.InferenceSession(args.policy + '/policy.onnx', options, providers=['CPUExecutionProvider'])
    single, name = net.get_inputs()[0].shape[0] == 1, net.get_inputs()[0].name

    def act(obs):
        if single:
            return np.concatenate([net.run(None, {name: o[None]})[0] for o in obs])
        return net.run(None, {name: obs})[0]
    rows, n = [], args.robots
    if args.deployed:                                   # with this policy's own gains, not the trainer's template
        lt.template_directory = lambda robot: args.policy
    deployed = [LeggedPolicy(PolicyContract.load(args.policy), model_path=args.policy + '/policy.onnx')
                for _ in range(n if args.deployed else 0)]

    def act_deployed(env, command):
        q, v = env._split(env.state)
        for i, policy in enumerate(deployed):
            policy.step(LeggedState(dict(zip(env.names, q[i, env.qpos_index])), dict(zip(env.names, v[i, env.qvel_index])),
                                    q[i, 3:7], v[i, 3:6]), command)
        return np.array([policy.actions for policy in deployed])
    normal = np.array([-math.sin(math.radians(args.slope)), 0, math.cos(math.radians(args.slope))])
    for case in args.cases.split(','):
        env, ground = environment(args.robot, args.slope, n, case)
        m, d = env.model, mujoco.MjData(env.model)
        feet = {int(g) for foot in lt._feet(m) for g in foot[1]}
        for command in COMMANDS:
            env.rng = np.random.default_rng(5)
            env.reset_all()
            for policy in deployed:
                policy.reset()
            alive, sums, count, height, depth, sideways = np.ones(n, bool), np.zeros((n, 3)), 0, [], [], []
            for step in range(round(6 / env.dt)):
                env.commands[:] = command
                _, _, done, _ = env.step(act_deployed(env, command) if deployed else act(env.observations().astype(np.float32)))
                alive &= ~done
                if step * env.dt < 2:
                    continue
                q, v = env._split(env.state)
                sums += np.column_stack([lt._quat_rotate_inverse(q[:, 3:7], v[:, :3])[:, :2], v[:, 5]])
                height.append(env.base_height(q) / env.stand_height)
                count += 1
                if step % 10 == 0:
                    for i in np.flatnonzero(alive):
                        d.qpos[:], d.qvel[:] = q[i], v[i]
                        mujoco.mj_forward(m, d)
                        for c in d.contact:
                            foot = feet & {int(g) for g in c.geom}
                            if ground in c.geom and foot:
                                g = foot.pop()
                                sideways.append(abs(c.frame[:3] @ normal) < math.cos(math.radians(45)))
                                depth.append(m.geom_size[g][0] - d.geom_xpos[g] @ normal)
            asked = np.array(command)
            share = ((sums / count) @ asked / (asked @ asked))[alive]
            row = dict(case=case, command=command, falls=int((~alive).sum()), robots=n)
            if alive.any():
                row.update(share_10_50_90=np.round(np.percentile(share, (10, 50, 90)), 2).tolist(),
                           height=round(float(np.median(np.array(height)[:, alive])), 3))
            if depth:
                row.update(foot_depth_mm_50_90=np.round(np.percentile(depth, (50, 90)) * 1e3, 1).tolist(),
                           sideways_contacts=round(float(np.mean(sideways)), 3))
            rows.append(row)
            print(row, flush=True)
            Path(args.out).write_text(json.dumps(dict(policy=args.policy, slope_deg=args.slope, rows=rows), indent=1) + '\n')


if __name__ == '__main__':
    main()
