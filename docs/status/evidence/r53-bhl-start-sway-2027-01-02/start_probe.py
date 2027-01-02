"""Repeat the humanoid's walk start offline: hold, settle ramp, hand over, walk. Delays and start speed are random.

  source install/setup.bash; PYTHONPATH=src/robot_lab_adapter:src/robot_lab_mujoco/python:$PYTHONPATH \
    python3 docs/status/evidence/r53-bhl-start-sway-2027-01-02/start_probe.py --n 50 --first 1000 --delay 0 0.005 --pd 120 4
"""
import argparse, math, os, random, sys
sys.path.insert(0, 'docs/status/evidence/r53-bhl-gui-drive-2026-09-24')
import numpy as np
import mujoco
from probe_contact_parity import build_common
from robot_lab_adapter.bhl_balance import (BHL_JOINT_NAMES, BodyState, EFFORT_LIMIT, START_PD_ARMS, START_PD_LEGS,
                                           balance_targets, pd_effort_command)
from robot_lab_adapter.bhl_policy import (BhlPolicyController, StartupSettle, YawRateBoost, load_lab_adapter,
                                          load_policy_config, quaternion_tilt)
p = argparse.ArgumentParser()
p.add_argument('--n', type=int, default=20); p.add_argument('--first', type=int, default=0)
p.add_argument('--delay', type=float, nargs=2, default=(0.0, 0.008)); p.add_argument('--settle', type=float, default=2.0)
p.add_argument('--walk-at', type=float, default=2.0, help='walk command, seconds after the first zero command')
p.add_argument('--vx', type=float, default=0.25); p.add_argument('--wz', type=float, default=0.0)
p.add_argument('--hold', type=float, default=5.0); p.add_argument('--push', type=float, default=0.02)
p.add_argument('--pd', type=float, nargs=2, help='leg Kp Kd until the policy takes over; arms get half')
p.add_argument('-v', action='store_true')
a = p.parse_args()
LEGS, ARMS = (tuple(a.pd), (a.pd[0] / 2, a.pd[1] / 2)) if a.pd else (START_PD_LEGS, START_PD_ARMS)
D = os.path.abspath('src/robot_lab_adapter/policies/bhl_firefighter_f3')
cfg = load_policy_config(upstream=D); lab = load_lab_adapter(D)
model = build_common(); dt = model.opt.timestep
if a.v: print('dt', dt, 'cone', model.opt.cone, 'nu', model.nu, model.nq)
ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in BHL_JOINT_NAMES]
qa = model.jnt_qposadr[ids]; va = model.jnt_dofadr[ids]
act = [next(i for i in range(model.nu) if model.actuator_trnid[i, 0] == j) for j in ids]
free = int(np.where(model.jnt_type == 0)[0][0]); fq = model.jnt_qposadr[free]; fv = model.jnt_dofadr[free]
gains = [(k, d, min(float(l), EFFORT_LIMIT)) for k, d, l in
         (dict(zip(cfg.joints, zip(cfg.kp, cfg.kd, cfg.effort_limits)))[n] for n in BHL_JOINT_NAMES)]


def run(seed):
    rng = random.Random(seed)
    data = mujoco.MjData(model)
    data.qpos[fq + 2] = -0.038
    data.qpos[fq + 3] = 1.0
    mujoco.mj_forward(model, data)
    for i in range(6): data.qvel[fv + i] = rng.gauss(0, a.push)
    ctl = BhlPolicyController(cfg); settle = StartupSettle(cfg.hold_pose(), a.settle); servo = YawRateBoost(lab.yaw_servo_gain)
    hist = []; targets = {}; queue = []; commanded = False
    phase = rng.randrange(round(0.04 / dt)); ephase = rng.randrange(round(0.004 / dt)) if dt < 0.004 else 0
    start = 1.0 + rng.random() * 0.04; out = dict(pre=0, post=0, fell=None, tilt_h=None)
    for k in range(round((start + a.walk_at + a.hold) / dt)):
        t = k * dt
        quat = data.qpos[fq + 3:fq + 7]; ori = (quat[1], quat[2], quat[3], quat[0])
        hist.append((dict(zip(BHL_JOINT_NAMES, data.qpos[qa])), dict(zip(BHL_JOINT_NAMES, data.qvel[va])), ori,
                     tuple(data.qvel[fv + 3:fv + 6])))
        tilt = quaternion_tilt(*ori)
        if start + a.walk_at - 1 <= t < start + a.walk_at: out['pre'] = max(out['pre'], tilt)
        if t >= start + a.walk_at: out['post'] = max(out['post'], tilt)
        if out['fell'] is None and tilt > 0.7: out['fell'] = t - start; break
        commanded = t >= start
        lag = lambda: hist[max(0, len(hist) - 1 - round(rng.uniform(*a.delay) / dt))]
        if k % round(0.04 / dt) == phase:
            q, dq, o, g = lag()
            if not commanded: targets = settle.hold_targets(q)
            elif not settle.settled:
                if not settle.active: settle.start(q)
                targets, _ = settle.targets(q, 0.04)
            else:
                if out['tilt_h'] is None: out['tilt_h'] = tilt; out['rate_h'] = math.hypot(g[0], g[1]); out['t_h'] = t - start
                c = (a.vx, 0.0, a.wz) if t >= start + a.walk_at else (0.0, 0.0, 0.0)
                targets = ctl.update(command=[lab.forward_command(c[0]), 0.0, servo.command(c[2], g[2], 0.04)], gyro=g,
                                     orientation=o, measured_positions=q, measured_velocities=dq).position_targets
        if k % round(0.004 / dt) == ephase and targets:
            q, dq, o, g = lag()
            if not settle.settled:
                e = pd_effort_command(balance_targets(targets, BodyState.from_quaternion(*o)), q, dq, LEGS, ARMS)
                u = [e[n] for n in BHL_JOINT_NAMES]
            else:
                u = [max(-l, min(l, kp * (targets[n] - q[n]) - kd * dq[n])) for n, (kp, kd, l) in zip(BHL_JOINT_NAMES, gains)]
            data.ctrl[act] = u
        mujoco.mj_step(model, data)
    out['x'] = data.qpos[fq]
    return out


falls = 0; rows = []
for s in range(a.first, a.first + a.n):
    r = run(s); rows.append(r); falls += r['fell'] is not None
    if a.v or r['fell'] is not None:
        print(s, {k: (round(float(v), 3) if v is not None else None) for k, v in r.items()}, flush=True)
pre = sorted(r['pre'] for r in rows)
post = sorted(r['post'] for r in rows)
print(vars(a), 'falls %d/%d' % (falls, a.n), 'pre median %.3f max %.3f' % (pre[len(pre) // 2], pre[-1]),
      'post median %.3f max %.3f' % (post[len(post) // 2], post[-1]), flush=True)
