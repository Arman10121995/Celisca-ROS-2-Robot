#!/usr/bin/env python3
"""Hold a part in a Robotiq hand on MuJoCo, move the arm, report how far the part creeps up the pads.

The whole FER arm with the installed profile, the spawner's own couplings, pads and servos. The part is held in place
while the hand closes with the lab task's squeeze (45 mrad past contact), then released; after one still second the
shoulder swings by 0.15 rad and back. Usage: grip_probe.py [before|after]"""
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from robot_lab_adapter.legged_training import _package_map
from robot_lab_utils.installed_assets import installed_profiles
from robot_lab_utils.urdf_articulation import URDFArticulation, add_mujoco_articulation_actuators
import robot_lab_mujoco.mujoco_spawner as ms

FRICTION = '1 .005 .0001'
# part: NoSlip iterations of its map
PARTS = {'arch': 10, 'offset': 10, 'cube': 0, 'box': 0}
SQUEEZE, SETTLE, STILL, SWING = .045, 2.5, 1., 5.5


def add_part(world, part):
    body = ET.SubElement(world, 'body', name='part', pos='0 0 5')
    ET.SubElement(body, 'freejoint', name='part_free')
    if part in ('arch', 'offset'):
        shift = 0. if part == 'arch' else .025
        ET.SubElement(body, 'geom', type='box', size='.055 .0305 .01', pos='%g 0 -.012' % shift, mass='.04', friction=FRICTION)
        ET.SubElement(body, 'geom', type='cylinder', size='.02 .034', pos='0 0 .031', mass='.02', friction=FRICTION)
        return .04
    size, mass = ((.02, .02, .02), .05) if part == 'cube' else ((.05, .05, .04), .2)
    ET.SubElement(body, 'geom', type='box', size='%g %g %g' % size, mass=str(mass), friction=FRICTION)
    return 2*size[0]


def run(case):
    robot, part, soft, height = case
    profile = installed_profiles('robots')[robot]
    urdf = Path(profile['xacro']).read_text()
    config = dict(profile['articulation'])
    if not soft:
        config.pop('mujoco_soft_grip', None)
    contract = URDFArticulation(config, urdf, profile['xacro'])
    text = ms._build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='p')
    root = ET.fromstring(ms._add_mechanical_couplings(add_mujoco_articulation_actuators(text, contract), contract))
    width = add_part(root.find('worldbody'), part)
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
    m.opt.cone, m.opt.impratio = int(mujoco.mjtCone.mjCONE_ELLIPTIC), ms.GRASP_IMPRATIO
    m.opt.noslip_iterations = PARTS[part]
    ms._firm_pads(m, config['mujoco_firm_pads'])
    ms._soft_grip(m, contract, config['mujoco_firm_pads'])
    d, pick, home = mujoco.MjData(m), profile['pick_place'], config['home']
    q = {n: m.jnt_qposadr[m.joint(n).id] for n in contract.joints}
    v = {n: m.jnt_dofadr[m.joint(n).id] for n in contract.joints}
    for name, value in home.items():
        d.qpos[q[name]] = value
    mujoco.mj_forward(m, d)
    tool, body = m.body(pick['tool_body']).id, m.body('part').id
    (driver, samples), = config['grip_aperture'].items()
    samples = np.array(samples)
    closed = np.interp(-width, -samples[:, 1], samples[:, 0]) + SQUEEZE
    reach = np.interp(width, *np.array(sorted(pick['pad_reach'])).T)
    frame = d.xmat[tool].reshape(3, 3).copy()
    centre = d.xpos[tool] + frame @ (np.array(pick['tcp_offset']) + [0, 0, reach])
    yaw = math.atan2(frame[1, 1], frame[0, 1])
    pose = [*(centre - [0, 0, height]), math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
    ratio = {n: contract.couplings[n]['multiplier'] if n in contract.couplings else 1. for n in pick['finger_joints']}
    free, speed = m.jnt_qposadr[m.joint('part_free').id], m.jnt_dofadr[m.joint('part_free').id]
    dofs = [v[n] for n in pick['arm_joints']+pick['finger_joints']]
    actuators = {n: m.actuator(n+'_articulation').id for n in contract.joints if not contract.couplings.get(n, {}).get('passive')}
    trace = []
    while d.time < SETTLE+STILL+SWING:
        for name, a in actuators.items():
            d.ctrl[a] = ratio[name]*min(closed, closed*d.time/1.8) if name in ratio else home.get(name, 0.)
        swing = max(0., d.time-SETTLE-STILL)
        shoulder = pick['arm_joints'][1]
        d.ctrl[actuators[shoulder]] = home[shoulder] + .15*(.5-.5*math.cos(2*math.pi*swing/3))
        d.qfrc_applied[:] = 0.
        d.qfrc_applied[dofs] = d.qfrc_bias[dofs]
        if d.time < SETTLE:
            d.qpos[free:free+7], d.qvel[speed:speed+6] = pose, 0.
        mujoco.mj_step(m, d)
        if d.time > SETTLE:
            frame = d.xmat[tool].reshape(3, 3)
            tilt = math.degrees(math.acos(min(1., abs(frame[:, 2] @ d.xmat[body].reshape(3, 3)[:, 2]))))
            trace.append([-(frame.T @ (d.xpos[body]-d.xpos[tool]))[2], tilt, d.qpos[q[driver]]])
    trace, force, load = np.array(trace), np.zeros(6), 0.
    for i in range(d.ncon):
        if body in (m.geom_bodyid[d.contact[i].geom1], m.geom_bodyid[d.contact[i].geom2]):
            mujoco.mj_contactForce(m, d, i, force)
            load += force[0]/2
    return 1e3*(trace[-1, 0]-trace[0, 0]), trace[:, 1].max(), 1e3*trace[250:, 2].std(), load


if __name__ == '__main__':
    states = {'before': [False], 'after': [True]}.get(sys.argv[1] if len(sys.argv) > 1 else '', [False, True])
    with Pool(2) as pool:
        for soft in states:
            for robot in ('asset_robotiq_fer', 'asset_robotiq140_fer'):
                for part in PARTS:
                    if (robot, part) == ('asset_robotiq_fer', 'box'):
                        continue   # wider than the hand
                    heights = np.linspace(.017, .063, 12) if PARTS[part] else np.linspace(-.01, .01, 5)
                    r = np.array(pool.map(run, [(robot, part, soft, float(h)) for h in heights], chunksize=1))
                    print('%-6s %-20s %-6s creep %+6.2f to %+5.2f mm  tilt %4.1f deg  knuckle %.2f mrad  force per pad %3.0f-%3.0f N' % (
                        'after' if soft else 'before', robot, part, r[:, 0].min(), r[:, 0].max(), r[:, 1].max(),
                        r[:, 2].max(), r[:, 3].min(), r[:, 3].max()), flush=True)
