#!/usr/bin/env python3
"""Deterministic collision heightfields for bounded source-gait adaptation.

``gait_low_relief`` has 8 mm of relief, inside every multi-leg model's
``terrain_relief_m``. ``gait_rough_relief`` has 40 mm: inside the octopod's and
centipede's 3 cm limit, outside the hexapod's 7.5 mm one (it must refuse).

Both are open, so a lidar has nothing to map in them. The ``_room`` variants put
the same relief in a 6 m walled room with four boxes for saved-map navigation.
"""
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image
import yaml


# Name, centre x/y, size x/y; placed off the walking line y=0 and without symmetry,
# so a scan matches one pose only.
ROOM=6.
WALLS=[('wall_north',0.,2.95,6.,.1),('wall_south',0.,-2.95,6.,.1),
       ('wall_east',2.95,0.,.1,5.8),('wall_west',-2.95,0.,.1,5.8)]
BOXES=[('box_a',1.2,1.5,.5,.5),('box_b',.6,-1.7,.4,.8),('box_c',-1.6,2.,.6,.3),('box_d',2.3,-.5,.3,.6)]
HEIGHT=.6


def add_box(scene,name,x,y,sx,sy):
    model=ET.SubElement(scene,'model',name=name)
    ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text='%g %g %g 0 0 0'%(x,y,HEIGHT/2)
    link=ET.SubElement(model,'link',name='link')
    for tag in ('collision','visual'):
        element=ET.SubElement(link,tag,name=tag)
        ET.SubElement(ET.SubElement(ET.SubElement(element,'geometry'),'box'),'size').text='%g %g %g'%(sx,sy,HEIGHT)
        if tag=='visual':ET.SubElement(ET.SubElement(element,'material'),'diffuse').text='.55 .6 .65 1'


def generate(name,relief,size=4.,boxes=()):
    base=Path(__file__).resolve().parent
    spec=importlib.util.spec_from_file_location('heightfield_generator',base/'gen_heightfield_arena.py')
    helper=importlib.util.module_from_spec(spec);spec.loader.exec_module(helper)
    helper.WORLD_NAME=name;helper.SIZE_X=helper.SIZE_Y=size;helper.SIZE_Z=relief
    helper.elevation=lambda x,y,seed:relief/2*np.sin(8*x)*np.cos(5*y)
    image,_,_=helper.build_raster(7)
    root=base.parent/'maps'/name;worlds=root/'worlds';maps=root/'maps'
    worlds.mkdir(parents=True,exist_ok=True);maps.mkdir(exist_ok=True)
    image.save(worlds/'terrain.png')
    (worlds/'terrain_visual.obj').write_bytes(helper.build_mesh((worlds/'terrain.png').read_bytes()))
    world=ET.fromstring(helper.build_world('terrain.png','terrain_visual.obj').replace('<mu>100</mu><mu2>50</mu2>','<mu>0.9</mu><mu2>0.9</mu2>'))
    scene=world.find('world')
    marker=scene.find("model[@name='spawn_marker']")
    if marker is not None:scene.remove(marker)
    for box in boxes:add_box(scene,*box)
    world=ET.tostring(world,encoding='unicode')
    (worlds/(name+'.world')).write_text(world)
    cells=round(size/.05)
    occupancy=np.full((cells,cells),254,dtype=np.uint8)
    if boxes:
        centre=(np.arange(cells)+.5)*.05-size/2
        for _,x,y,sx,sy in boxes:
            occupancy[np.ix_(abs(centre[::-1]-y)<sy/2+1e-6,abs(centre-x)<sx/2+1e-6)]=0
    else:occupancy[:4]=occupancy[-4:]=0;occupancy[:,:4]=occupancy[:,-4:]=0
    Image.fromarray(occupancy).save(maps/'map.pgm')
    (maps/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=.05,origin=[-size/2,-size/2,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
    spec=importlib.util.spec_from_file_location('mjcf_generator',base/'gen_mjcf_worlds.py')
    mjcf=importlib.util.module_from_spec(spec);spec.loader.exec_module(mjcf)
    assets=base.parent/'mjcf/assets'/name;assets.mkdir(parents=True,exist_ok=True)
    converted,skipped=mjcf.convert_world(str(worlds/(name+'.world')),name,asset_dir=str(assets))
    if skipped:raise ValueError('Incomplete relief collision conversion: '+str(skipped))
    (base.parent/'mjcf'/(name+'.xml')).write_text(converted.replace(str(assets),'assets/'+name))


if __name__=='__main__':
    generate('gait_low_relief',.008)
    generate('gait_rough_relief',.04)
    generate('gait_low_relief_room',.008,ROOM,WALLS+BOXES)
    generate('gait_rough_relief_room',.04,ROOM,WALLS+BOXES)
