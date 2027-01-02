"""Drop nine free boxes from 10 cm on the floor of mesh worlds, without and with their twins. Arguments: map names."""
import sys, xml.etree.ElementTree as ET, pathlib, numpy as np, mujoco
from robot_lab_mujoco.mujoco_spawner import MuJoCoSpawner, _stage_world_meshes
from robot_lab_mujoco.world_collision import configure_world_midphase, compile_world
SIZES = {'cube4cm': (.02,.02,.02,.05), 'parcel': (.15,.1,.08,1.), 'base': (.3,.2,.1,20.), 'flat': (.1,.1,.01,.3)}
for n in sys.argv[1:]:
    w = pathlib.Path('src/robot_lab_maps/mjcf/%s.xml' % n).resolve()
    base = _stage_world_meshes(MuJoCoSpawner._absolutize_asset_paths(w.read_text(), str(w.parent)))
    for dt in (.002,):
        for name, (x, y, z, m) in SIZES.items():
            out = []
            for kind in ('box', 'twin'):
                root = ET.fromstring(base); wb = root.find('worldbody')
                o = root.find('option')
                if o is None: o = ET.SubElement(root, 'option')
                o.set('timestep', str(dt))
                mem = root.find('size')
                if mem is None: mem = ET.SubElement(root, 'size')
                mem.set('memory', '400M')
                P = [(a, b) for a in (-1.3, .0, 1.3) for b in (-1.1, .2, 1.4)]
                for i, (a, b) in enumerate(P):
                    bd = ET.Element('body', name='probe%d' % i, pos='%g %g %g' % (a, b, z + .1)); ET.SubElement(bd, 'freejoint')
                    ET.SubElement(bd, 'geom', mass=str(m), contype='1', conaffinity='1', type='box', size='%g %g %g' % (x, y, z))
                    wb.insert(i, bd)
                mo = compile_world(ET.tostring(root, encoding='unicode'))[0] if kind == 'twin' else mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode')); d = mujoco.MjData(mo)
                configure_world_midphase(mo)
                for _ in range(int(2/dt)): mujoco.mj_step(mo, d)
                h = d.qpos[:63].reshape(9, 7)[:, 2] - z
                out.append('%s fell %d/9 (median bottom %.3f)' % (kind, (h < -.1).sum(), np.median(h)))
            print(n, 'flex %d' % mo.nflex, 'dt', dt, name, '|', ' | '.join(out), flush=True)
