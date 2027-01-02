"""Drive a box, a cylinder and a box with its twin (20 kg, 100 N at most) into mesh walls at 0.5 m/s. Arguments: map names."""
import sys, xml.etree.ElementTree as ET, pathlib, numpy as np, mujoco
from robot_lab_mujoco.mujoco_spawner import MuJoCoSpawner, _stage_world_meshes
from robot_lab_mujoco.world_collision import compile_world, configure_world_midphase, RANGE_SENSOR_GEOMGROUP
H=(.3,.2,.1)
for n in sys.argv[1:]:
    w = pathlib.Path('src/robot_lab_maps/mjcf/%s.xml' % n).resolve()
    base = _stage_world_meshes(MuJoCoSpawner._absolutize_asset_paths(w.read_text(), str(w.parent)))
    m0 = mujoco.MjModel.from_xml_string(base); d0 = mujoco.MjData(m0); mujoco.mj_forward(m0, d0)
    gg = np.array(RANGE_SENSOR_GEOMGROUP, np.uint8); rays = []
    for o in [(0,0,.3),(1,1,.3),(-1,.5,.3)]:
        for a in np.arange(0, 2*np.pi, np.pi/4):
            g = np.zeros(1, np.int32); r = mujoco.mj_ray(m0, d0, np.array(o, float), np.array([np.cos(a), np.sin(a), 0]), gg, 1, -1, g, None)
            if .8 < r < 12: rays.append((o, a, r))
    for kind in ('box', 'cylinder', 'twin'):
        past = []
        for o, a, r in rays:
            root = ET.fromstring(base); wb = root.find('worldbody'); op = root.find('option')
            if op is None: op = ET.SubElement(root, 'option')
            op.set('timestep', '0.002'); op.set('gravity', '0 0 0')
            mem = root.find('size')
            if mem is None: mem = ET.SubElement(root, 'size')
            mem.set('memory', '300M')
            s = max(0, r - .6)
            bd = ET.Element('body', name='probe', pos='%g %g %g' % (o[0]+s*np.cos(a), o[1]+s*np.sin(a), o[2]), euler='0 0 %g' % (np.degrees(a) if root.find('compiler') is None or root.find('compiler').get('angle') != 'radian' else a))
            ET.SubElement(bd, 'joint', name='p', type='slide', axis='1 0 0')
            ET.SubElement(bd, 'geom', mass='20', **({'type':'cylinder','size':'.3 .1'} if kind=='cylinder' else {'type':'box','size':'%g %g %g'%H}))
            wb.insert(0, bd)
            ac = root.find('actuator')
            if ac is None: ac = ET.SubElement(root, 'actuator')
            ET.SubElement(ac, 'velocity', joint='p', kv='200', forcerange='-100 100')
            mo = (compile_world(ET.tostring(root, encoding='unicode'))[0] if kind=='twin' else mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))); d = mujoco.MjData(mo); configure_world_midphase(mo)
            d.ctrl[-1] = .5
            for _ in range(1500): mujoco.mj_step(mo, d)
            past.append(s + d.qpos[0] + .3 - r)      # front face beyond the surface
        past = np.array(past)
        print(n, kind, 'rays', len(rays), 'passed through (front > 0.2 m beyond)', (past > .2).sum(), 'median front past surface %.3f' % np.median(past), flush=True)
