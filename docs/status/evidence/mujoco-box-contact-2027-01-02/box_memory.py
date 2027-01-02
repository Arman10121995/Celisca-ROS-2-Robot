"""Contact memory and step time of a column of nine boxes near the floor of a mesh world. Arguments: map names."""
import sys,time,pathlib,numpy as np,mujoco,xml.etree.ElementTree as ET
from robot_lab_mujoco.mujoco_spawner import MuJoCoSpawner,_stage_world_meshes
from robot_lab_mujoco.world_collision import compile_world,configure_world_midphase,StaticFlexCulling
for n in sys.argv[1:]:
    w=pathlib.Path('src/robot_lab_maps/mjcf/%s.xml'%n).resolve()
    base=_stage_world_meshes(MuJoCoSpawner._absolutize_asset_paths(w.read_text(),str(w.parent)))
    for shape in ('cylinder','box'):
      r=ET.fromstring(base); s=r.find('size')
      if s is None: s=ET.SubElement(r,'size')
      s.set('memory','600M')
      b=ET.SubElement(r.find('worldbody'),'body',pos='0 0 .3'); ET.SubElement(b,'joint',type='slide',axis='0 0 1',range='-.02 .02',limited='true')
      for i in range(9): ET.SubElement(b,'geom',type=shape,size='.3 .2 .05' if shape=='box' else '.3 .05',pos='0 0 %g'%(i*.12),mass='2')
      t=ET.tostring(r,encoding='unicode')
      for k,m in (('plain',mujoco.MjModel.from_xml_string(t)),)+((('twins',compile_world(t)[0]),) if shape=='box' else ()):
        configure_world_midphase(m); d=mujoco.MjData(m); c=StaticFlexCulling(m,d); init=d.maxuse_stack/1e6
        d=mujoco.MjData(m); mujoco.mj_forward(m,d) ; near=0; t1=0
        d=mujoco.MjData(m); mujoco.mj_kinematics(m,d); near=c.update(m,d)
        mujoco.mj_step(m,d,100); t0=time.perf_counter(); mujoco.mj_step(m,d,300)
        print(n,shape,k,'%.2f ms'%((time.perf_counter()-t0)/.3),'init stack %.0f MB'%init,'run %.0f MB'%(d.maxuse_stack/1e6),'near flexes',near,'of',m.nflex,flush=True)
