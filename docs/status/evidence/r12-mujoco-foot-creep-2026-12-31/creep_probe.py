#!/usr/bin/env python3
"""Walk and stand deployed policies on a tilted plane under several MuJoCo contact settings.

    creep_probe.py OUT.json POLICY_DIR... [--slopes 0,10,20] [--settings cone:impratio:noslip,...]

The plane is tilted, not gravity: the policy reads its attitude. Facing uphill,
downhill and across. 4 s walking at 0.4 m/s, then 6 s of zero command. Reported:
  slip   mean downhill speed of the ground contact points while touching, walking [mm/s]
  stand  downhill speed of the base over the last 3 s of standing [mm/s]
  speed  walking speed over command (last 2.5 s of walking)
  us     wall time per physics step
"""
import argparse, json, time
from pathlib import Path
import mujoco
import numpy as np
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract


def quat(axis, angle):
    q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, np.array(axis, float), angle); return q


def mul(a, b):
    q = np.zeros(4); mujoco.mju_mulQuat(q, a, b); return q


def plant(contract, slope):
    """The training plant with its floor compiled tilted: a tilt written into a compiled
    model is ignored by the same-frame shortcut and by the collision bounding boxes."""
    build = lt.build_model_xml
    w, x, y, z = quat((0, 1, 0), -np.radians(slope))
    lt.build_model_xml = lambda *a, **k: build(*a, **k).replace(
        'name="training_floor"', 'name="training_floor" quat="%.9g %.9g %.9g %.9g"' % (w, x, y, z))
    try:
        return lt.LeggedTrainingEnv(contract.source['profile'], 'walk', 1, seed=11, episode_s=1e9, terrain='flat')
    finally:
        lt.build_model_xml = build


def run(env, policy, slope, heading, setting, walk_s=4., stand_s=6., speed=.4):
    model, data = env.model, mujoco.MjData(env.model)
    cone, impratio, noslip = setting
    model.opt.cone = getattr(mujoco.mjtCone, 'mjCONE_' + cone.upper())
    model.opt.impratio, model.opt.noslip_iterations = impratio, noslip
    floor = model.geom('training_floor').id
    tilt = quat((0, 1, 0), -np.radians(slope))
    up = np.array([np.cos(np.radians(slope)), 0, np.sin(np.radians(slope))])   # uphill along the plane
    normal = np.array([-up[2], 0, up[0]])
    env.reset_all()
    qpos, qvel = env._split(env.state)
    data.qpos[:] = qpos[0]; data.qvel[:] = 0
    data.qpos[env.qpos_index] = env.contract.default_dof_pos
    data.qpos[:3] = normal * (env.stand_height + .01)
    data.qpos[3:7] = mul(tilt, quat((0, 0, 1), np.radians(heading)))
    mujoco.mj_forward(model, data)
    assert np.allclose(data.geom_xmat[floor].reshape(3, 3)[:, 2], normal, atol=1e-6)
    policy.reset()
    c, slips, base = env.contract, [], []
    spent, steps, vel, jac = 0., 0, np.zeros(6), np.zeros((3, model.nv))
    for step in range(round((walk_s + stand_s) / env.dt)):
        t = step * env.dt
        asked = (speed, 0., 0.) if t < walk_s else (0., 0., 0.)
        policy.step(LeggedState(dict(zip(env.names, data.qpos[env.qpos_index])),
                                dict(zip(env.names, data.qvel[env.qvel_index])),
                                data.qpos[3:7].copy(), data.qvel[3:6].copy()), asked)
        env.actions = np.clip(np.asarray(policy.actions, float)[None], c.clip_actions_lower, c.clip_actions_upper)
        data.ctrl[env.actuator_index] = env._targets()[0]
        for _ in range(c.decimation):
            t0 = time.perf_counter(); mujoco.mj_step(model, data); spent += time.perf_counter() - t0; steps += 1
            if 1. < t < walk_s:
                for k in range(data.ncon):
                    contact = data.contact[k]
                    if floor in contact.geom:
                        body = model.geom_bodyid[contact.geom[0] + contact.geom[1] - floor]
                        mujoco.mj_jac(model, data, jac, None, contact.pos, body)
                        slips.append(-(jac @ data.qvel) @ up)
        base.append(data.qpos[:3].copy())
        if (data.qpos[:3] @ normal) < .4 * env.stand_height or not np.isfinite(data.qpos[2]):
            return dict(fell=round(t, 2))
    base = np.array(base); at = lambda s: base[min(len(base) - 1, round(s / env.dt))]
    ahead = np.cos(np.radians(heading)) * up + np.sin(np.radians(heading)) * np.array([0, 1, 0])
    return dict(slip=round(float(np.mean(slips)) * 1e3, 1),
                stand=round(float((at(walk_s + stand_s - 3) - base[-1]) @ up) / 3 * 1e3, 1),
                speed=round(float((at(walk_s) - at(walk_s - 2.5)) @ ahead) / 2.5 / speed, 2),
                us=round(spent / steps * 1e6))


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('out'); p.add_argument('policies', nargs='+')
    p.add_argument('--slopes', default='0,10,20')
    p.add_argument('--settings', default='pyramidal:1:0,pyramidal:10:0,pyramidal:100:0,elliptic:1:0,elliptic:10:0,elliptic:100:0,pyramidal:1:5,elliptic:1:5')
    a = p.parse_args(); report = []
    for directory in a.policies:
        contract = PolicyContract.load(directory)
        slopes = [float(v) for v in a.slopes.split(',')]
        height = plant(contract, 0.).stand_height
        plants = {v: plant(contract, v) for v in slopes}
        env = plants[slopes[0]]
        for item in plants.values():
            item.stand_height = height
        policy = LeggedPolicy(contract, model_path=str(Path(directory) / 'policy.onnx'))
        print('==', Path(directory).name, 'dt', env.model.opt.timestep, flush=True)
        for text in a.settings.split(','):
            cone, imp, noslip = text.split(':'); setting = (cone, float(imp), int(noslip))
            for slope in slopes:
                rows = [run(plants[slope], policy, slope, h, setting) for h in (0, 180, 90)]
                report.append(dict(policy=directory, setting=text, slope=slope, headings=rows))
                print('%-16s %4.0f ' % (text, slope), ' | '.join(
                    'FELL %.1f' % r['fell'] if 'fell' in r else 'slip %6.1f stand %6.1f speed %.2f %4d us' % (r['slip'], r['stand'], r['speed'], r['us'])
                    for r in rows), flush=True)
                Path(a.out).write_text(json.dumps(report, indent=1) + '\n')
