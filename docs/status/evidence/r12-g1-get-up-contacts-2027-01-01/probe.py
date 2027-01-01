"""The real controller node against the lab's MuJoCo G1, stepped by hand. args: joint-state period (physics steps), seeds, contacts, law (matched: as now; exact: the get-up gains in the actuators)"""
import sys, math, numpy as np, mujoco, rclpy
from types import SimpleNamespace as NS
from robot_lab_adapter.legged_training import build_model_xml
from robot_lab_adapter.legged_policy_controller import LeggedPolicyController
every, seeds, contact = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
law = sys.argv[4]; clock = [0.]; DELAY = 4  # steps between a state and its arrival
LeggedPolicyController.now = lambda self: clock[0]
sent = {}
def make():
    return LeggedPolicyController()
rclpy.init(args=['--ros-args','-p','policy:=g1_robomimic_locomotion','-p','recovery_policy:=g1_get_up'])
node = make(); c = node.contract; names = node.policy.names
def lab():
    import os
    from ament_index_python.packages import get_package_share_directory as sh
    from robot_lab_adapter.legged_training import robot_profiles, _package_map, mujoco_pd_config
    from robot_lab_mujoco.joint_pd import JointPDCommand
    from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf, _xacro_to_urdf, MuJoCoSpawner
    p = robot_profiles()['unitree_g1_29dof']; f = os.path.join(sh(p['package']), p['xacro']); u = _xacro_to_urdf(f)
    x = _build_mjcf_from_urdf(u, _package_map(u), robot_name='unitree_g1_29dof', base_dir=os.path.dirname(f))
    x = JointPDCommand(mujoco_pd_config(c)).add_actuators(x, 0.01)
    x = MuJoCoSpawner._merge_mjcf('src/robot_lab_maps/mjcf/nav_empty.xml', x)
    m = mujoco.MjModel.from_xml_string(x); print('lab opts', m.opt.timestep, m.opt.integrator, m.opt.cone); m.opt.integrator = 3
    return m
m = lab()
if contact=='sticking': m.opt.cone=1; m.opt.impratio=10.
print('dt', m.opt.timestep, 'nu', m.nu, 'mass', m.body_mass.sum())
jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
qi = m.jnt_qposadr[jid]; vi = m.jnt_dofadr[jid]
ai = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n + '_pd') for n in names]
def publish(targets):
    assert list(targets.names) == list(names); sent['ctrl'] = np.array(targets.position)
node.publish = publish
G0, B0 = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
def gains(kp, kd):
    m.actuator_gainprm[ai, 0], m.actuator_biasprm[ai, 1], m.actuator_biasprm[ai, 2] = kp, -kp, -kd
def exact():
    t = node.recovery_targets; i = [t.names.index(n) for n in names]
    sent['ctrl'] = np.array(t.position)[i]; gains(np.array(t.kp)[i], np.array(t.kd)[i])
def main_publish(t):
    publish(t); gains(np.array(c.rl_kp), np.array(c.rl_kd))
if law == 'exact':
    node.publish_recovery, node.publish = exact, main_publish
START = dict(front=(0, 1.5), side=(1.5, 0), any=None)
for kind, rp in START.items():
    for seed in range(seeds):
        rng = np.random.default_rng(seed); d = mujoco.MjData(m); clock[0] = 0.
        node.policy.reset(); node.recovery.reset(); node.recovering = False; node.switches = []; node.state = 'waiting_for_state'
        node.joints = node.imu = None; node.command_time = None
        r, p = rp or (rng.uniform(-3, 3), rng.uniform(-1.5, 1.5))
        qr, qp = np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(qr, np.array([1., 0, 0]), r); mujoco.mju_axisAngle2Quat(qp, np.array([0, 1., 0]), p)
        mujoco.mju_mulQuat(d.qpos[3:7], qp, qr); d.qpos[2] = .3; d.qpos[:2] = (0, -3)
        d.qpos[qi] = c.default_dof_pos + rng.normal(0, .15, 29); sent['ctrl'] = np.array(c.default_dof_pos); d.ctrl[ai] = sent['ctrl']
        mujoco.mj_forward(m, d)
        while any(c_.dist < 0 and not (m.geom_bodyid[c_.geom1] and m.geom_bodyid[c_.geom2]) for c_ in d.contact[:d.ncon]):
            d.qpos[2] += .02; mujoco.mj_forward(m, d)  # a link that starts inside the floor stays caught in it
        hist = []; T = 32.; m.actuator_gainprm[:], m.actuator_biasprm[:] = G0, B0; late = []
        for k in range(int(T / m.opt.timestep)):
            clock[0] = k * m.opt.timestep
            if k % every == 0: late.append((k + DELAY, d.qpos.copy(), d.qvel.copy()))
            if late and late[0][0] <= k:
                _, sq, sv = late.pop(0)
                node.on_joints(NS(name=names, position=list(sq[qi]), velocity=list(sv[vi])))
                w = sv[3:6]; q = sq[3:7]
                node.on_imu(NS(orientation=NS(w=q[0], x=q[1], y=q[2], z=q[3]), angular_velocity=NS(x=w[0], y=w[1], z=w[2])))
            if k % round(.02 / m.opt.timestep) == 0: node.tick()
            if node.switches and node.switches[-1]['to'] == 'main' and clock[0] > node.switches[-1]['t'] + 4: break
            if clock[0] > 99: node.command = [.3, 0., 0.]; node.command_time = clock[0]
            d.ctrl[ai] = sent['ctrl']; mujoco.mj_step(m, d)
            if k % round(.1 / m.opt.timestep) == 0:
                hist.append((clock[0], d.qpos[2], 1 - 2 * (d.qpos[4]**2 + d.qpos[5]**2), *d.qpos[:2]))
        n = sum(s['to'] == 'retry' for s in node.switches)
        caught = min([c_.dist for c_ in d.contact[:d.ncon]] or [0.]) * -1000
        print('%-5s %d %s retries %d, %.1f s, end z %.2f, deepest contact %.0f mm' % (kind, seed, 'up' if node.state == 'running' and d.qpos[2] > .62 else 'DOWN', n, clock[0], d.qpos[2], caught), flush=True)
