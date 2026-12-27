#!/usr/bin/env python3
"""Generate a static occupancy slice using the pinned Fortress map plugin.

Meshes are sliced at their actual world pose/scale into a collision mask;
the upstream plugin's invented 1 m mesh bounds are never used. Its AABB cell
checks remain conservative. Heightfields are tessellated with the shared
``robot_lab_utils.heightfield`` converter - the layout measured against
Gazebo - and sliced by the same plane, so terrain contributes real obstacles.
"""
import os
import signal
import sys

# A fresh exec child binds its lifetime to the GUI-owned generator process.
if len(sys.argv)>2 and sys.argv[1]=='--child':
    import ctypes
    if ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0)!=0 or os.getppid()!=int(sys.argv[2]):
        raise SystemExit(1)
    os.execvp(sys.argv[3],sys.argv[3:])

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

# ros2 run adds a CLI parent between the GUI and this generator. If that
# parent is terminated by Stop Generation or timeout, terminate here too.
# Gazebo's own lifetime is bound to this process by the --child entry above.
import ctypes
if __name__ == '__main__':
    generator_parent=os.getppid()
    if ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0)!=0 or os.getppid()!=generator_parent:
        raise SystemExit('Cannot bind the map generator to its parent process')

import numpy as np
import trimesh
import yaml
from PIL import Image,ImageDraw
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from robot_lab_utils.sdf_world import extract_static_shapes,uri_resolver,_rotate
from robot_lab_utils.mesh_assets import _load_indexed_mesh
from robot_lab_utils.heightfield import heightfield_grid

# Elevation tolerance when deciding whether terrain reaches a slice height.
# A raster quantises elevation to size_z/max_intensity, so an exact compare
# would drop the samples that sit precisely on the slice.
_HEIGHT_EPS=1e-6


def world_transform(shape):
    """4x4 transform placing a shape's local mesh at its composed world pose."""
    transform=trimesh.transformations.quaternion_matrix(shape['orientation'])
    transform[:3,3]=shape['position']
    return transform


def slice_mesh(shape,height,resolution):
    vertices,faces=_load_indexed_mesh(shape['mesh'])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    mesh.apply_scale(shape['scale'])
    mesh.apply_transform(world_transform(shape))
    # Path.discrete contains closed paths only. Open wall sheets and
    # nonmanifold junctions therefore disappeared from imported floor plans.
    # Rasterize every real triangle/plane segment, including open chains.
    segments=trimesh.intersections.mesh_plane(mesh,plane_origin=[0,0,height],
                                            plane_normal=[0,0,1])
    return list(segments),mesh.bounds


def segment_cells(start,end):
    """Every cell a segment passes through, in cell coordinates.

    The cells share edges, so the plugin's 8-connected flood cannot cross the
    line. A two pixel wide line drew each face up to one cell too far out,
    which moves AMCL's estimate by the same amount (simple_office, 2026-12-26).
    """
    start,end=np.asarray(start,float),np.asarray(end,float)
    cuts=[0.,1.]
    for a,b in zip(start,end):
        if a!=b:
            lines=np.arange(math.ceil(min(a,b)),math.floor(max(a,b))+1)
            cuts.extend((lines-a)/(b-a))
    cuts=np.unique(np.clip(cuts,0,1))
    middle=(cuts[:-1]+cuts[1:])/2
    cells=[]
    for t in middle:
        cell=tuple(int(v) for v in np.floor(start+t*(end-start)))
        if cells and cell[0]!=cells[-1][0] and cell[1]!=cells[-1][1]:
            cells.append((cell[0],cells[-1][1]))  # through a cell corner
        if not cells or cell!=cells[-1]:cells.append(cell)
    return cells


def prepare_mapping_world(source,destination,output,resolution,height,seed):
    # Several heights union their slices: a 5.6 cm floor board lies below the
    # 0.3 m slice and table tops above a low one (simple_office, 2026-11-28).
    heights=[float(v) for v in height] if isinstance(height,(list,tuple)) else [float(height)]
    height=heights[0]
    maps=Path(get_package_share_directory('robot_lab_maps'))
    dirs=[str(p) for p in maps.glob('maps/*/models')]+[str(source.parent),str(source.parent.parent/'models')]
    # The shared repo model set (AWS RoboMaker residential/warehouse furniture), as the
    # PyBullet, Isaac and PX4 world loaders search it: simple_office's desk, chair, board
    # and coffee table were unresolved, so its grid showed an empty room (2026-11-28).
    try:
        dirs.append(str(Path(get_package_share_directory('robot_lab_models'))/'models'))
    except Exception:
        pass
    # Installed external world datasets keep their model sets on the SSD (e.g. the
    # AWS RoboMaker residential furniture that the repo small_house world includes
    # by model://; R6.5, 2026-11-20). They are searched after the world's own.
    store=Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT','/workspace/molar/robot_lab_runtime'))/'external_assets'/'extracted'
    dirs+=sorted(str(p) for p in store.glob('*/*/*/models') if p.is_dir())
    shapes,skipped=extract_static_shapes(str(source),uri_resolver(dirs,get_package_share_directory),collision_only=True)
    rejected=[s for s in skipped if not s.startswith('actor ')]
    if rejected:
        raise ValueError('World geometry cannot be projected: '+'; '.join(rejected))
    projected=[];bounds=[];mesh_files={};mesh_paths=[];terrain_polygons=[]
    for shape in shapes:
        kind=shape['type']
        if kind=='plane':
            continue
        if kind=='mesh':
            for level in heights:
                paths,box=slice_mesh(shape,level,resolution)
                mesh_paths.extend(paths);bounds.extend(box)
            path=Path(shape['mesh']);mesh_files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        elif kind=='heightmap':
            # Terrain is a heightfield, so the 2D slice is decided directly by
            # elevation rather than by intersecting triangles: every sample at
            # or above the slice height is solid at that x/y.  This is exact
            # for a grid terrain and, unlike a mesh section, it also works for
            # the vertical wall of a step.  The raster is hashed so a
            # regenerated map traces back to its source terrain.
            vertices,faces=heightfield_grid(shape)
            section=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
            section.apply_transform(world_transform(shape))
            bounds.extend(section.bounds)
            path=Path(shape['heightmap']);mesh_files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
            from robot_lab_utils.occupancy_slice import terrain_slice_polygons
            for level in heights:
                terrain_polygons.extend(terrain_slice_polygons(
                    section.vertices, section.faces, level-_HEIGHT_EPS))
        else:
            projected.append(shape)
            size=shape['size']
            extent=np.array(size)/2 if kind=='box' else np.full(3,size[0])
            if kind=='cylinder':extent[2]=size[1]/2
            for signs in itertools.product((-1,1),repeat=3):
                bounds.append(np.array(shape['position'])+_rotate(extent*np.array(signs),shape['orientation']))
    reach=np.max(np.abs(np.asarray(bounds)[:,:2]),axis=0)+2 if bounds else np.array([10.,10.])
    # An even cell count keeps the centred origin on a cell boundary; an odd
    # one put warehouse_demo's origin half a cell off (V2, 2026-12-01).
    sizes=np.ceil(reach/resolution)*2*resolution
    if np.prod(sizes/resolution)>4_000_000:
        raise ValueError('More than 4 million grid cells; choose a coarser resolution')
    width,height_cells=(int(v/resolution) for v in sizes)
    mask=Image.new('L',(width,height_cells));draw=ImageDraw.Draw(mask)
    for path in mesh_paths:
        pixels=[((p[0]+sizes[0]/2)/resolution,(p[1]+sizes[1]/2)/resolution) for p in path]
        for start,end in zip(pixels,pixels[1:]):draw.point(segment_cells(start,end),fill=255)
    for polygon in terrain_polygons:
        pixels=[((p[0]+sizes[0]/2)/resolution,(p[1]+sizes[1]/2)/resolution) for p in polygon]
        draw.polygon(pixels,fill=255)
        draw.line(pixels+[pixels[0]],fill=255,width=2)
    # Compute conservative primitive bounds once rather than asking the
    # Gazebo ECM for every shape at every flood-fill cell in a large world.
    from robot_lab_utils.occupancy_slice import primitive_slice_cells
    for shape in projected:
        for level in heights:
            cells=primitive_slice_cells(shape,sizes,resolution,level)
            if cells is None:continue
            x0,y0,x1,y1=cells
            x0,y0=max(x0,0),max(y0,0);x1,y1=min(x1,width-1),min(y1,height_cells-1)
            if x0<=x1 and y0<=y1:draw.rectangle((int(x0),int(y0),int(x1),int(y1)),fill=255)
    mask_path=destination.with_suffix('.collision-mask')
    mask_path.write_bytes(f'{width} {height_cells}\n'.encode()+mask.tobytes())
    root=ET.Element('sdf',version='1.7');world=ET.SubElement(root,'world',name='robot_lab_map_generation')
    ET.SubElement(world,'plugin',filename='ignition-gazebo-physics-system',name='ignition::gazebo::systems::Physics')
    ET.SubElement(world,'plugin',filename='ignition-gazebo-scene-broadcaster-system',name='ignition::gazebo::systems::SceneBroadcaster')
    model=ET.SubElement(world,'model',name='static_projection');ET.SubElement(model,'static').text='true'
    link=ET.SubElement(model,'link',name='geometry')
    for index,shape in enumerate(projected):
        collision=ET.SubElement(link,'collision',name=f'collision_{index}')
        rpy=trimesh.transformations.euler_from_quaternion(shape['orientation'])
        ET.SubElement(collision,'pose').text=' '.join(str(v) for v in (*shape['position'],*rpy))
        geometry=ET.SubElement(collision,'geometry');kind=shape['type'];node=ET.SubElement(geometry,kind)
        if kind=='box':ET.SubElement(node,'size').text=' '.join(str(v) for v in shape['size'])
        else:
            ET.SubElement(node,'radius').text=str(shape['size'][0])
            if kind=='cylinder':ET.SubElement(node,'length').text=str(shape['size'][1])
    library=Path(get_package_prefix('robot_lab_maps'))/'lib/librobot_lab_2dmap_system.so'
    if not library.is_file():
        raise RuntimeError('Build robot_lab_maps with the ignition-gazebo6 development SDK to install its map plugin')
    plugin=ET.SubElement(world,'plugin',filename=str(library),name='ignition::gazebo::systems::OccupancyMapFromWorld')
    for name,value in [('map_resolution',resolution),('map_height',height),('map_size_x',sizes[0]),
                       ('map_size_y',sizes[1]),('init_robot_x',seed[0]),('init_robot_y',seed[1]),('output_path',output),
                       ('collision_mask_path',mask_path),('collision_mask_complete','true')]:
        ET.SubElement(plugin,name).text=str(value)
    ET.ElementTree(root).write(destination,encoding='unicode',xml_declaration=True)
    return {'source_world':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'mesh_sha256':mesh_files,'mesh_slice_paths':len(mesh_paths),'model_search_dirs':dirs,
            'mesh_mask_cells':int(np.sum(np.asarray(mask)>0)),'collision_count':len(projected),
            'projection_recipe':'complete-static-height-slice-v6',
            'terrain_slice_polygons':len(terrain_polygons),
            'heightfield_count':sum(1 for s in shapes if s['type']=='heightmap'),
            'resolution_m':resolution,'slice_height_m':height,
            **({'slice_heights_m':heights} if len(heights)>1 else {}),'seed_xy':seed,'skipped_dynamic_actors':skipped,
            'engine':'robotics-upo Fortress 317a17d4dc8004e14299d767278f0ecbcb857819 + Robot Lab mesh collision mask',
            'limits':'Static height slice, conservative AABB checks; heightmap cells are solid at or above the slice, so a multilevel terrain is not fully represented; preview is not navigation qualification'}


def hidden_surfaces(mask, image):
    """Collision surfaces the plugin left unknown, aligned with the PGM.

    Its flood fill starts at the seed and draws only what it reaches, so the
    panels inside an open shelf were missing although a lidar sees them
    (simple_office, 2026-12-27). Cells deep inside solid shapes stay unknown:
    drawn as occupied they would hide an AMCL pose that is off by their depth.
    """
    from scipy.ndimage import binary_dilation
    grid = np.flipud(mask)
    return grid & binary_dilation(~grid, np.ones((3, 3), bool)) & (image == 205)


def free_regions(mask, metadata, seed, min_area_m2=.25):
    """Connected free regions of the complete collision mask, aligned with the PGM.

    The mask is written with rows increasing in world y, the PGM with row 0
    at the top, so the grid is the mask flipped vertically (checked: every
    plugin-occupied cell lies on the mask). Regions touching the map border
    are the open outside; enclosed regions are rooms or courtyards.
    """
    from scipy.ndimage import label
    grid = np.flipud(mask)
    labels, count = label(~grid)
    rows, cols = grid.shape
    resolution, (ox, oy) = float(metadata['resolution']), metadata['origin'][:2]
    seed_col, seed_row = int((seed[0] - ox) / resolution), rows - 1 - int((seed[1] - oy) / resolution)
    seed_label = int(labels[seed_row, seed_col]) if 0 <= seed_row < rows and 0 <= seed_col < cols else 0
    border = set(np.unique(np.concatenate([labels[0], labels[-1], labels[:, 0], labels[:, -1]]))) - {0}
    regions = []
    for index in range(1, count + 1):
        cells = np.argwhere(labels == index)
        area = len(cells) * resolution ** 2
        if area < min_area_m2 and index != seed_label:
            continue
        r, c = cells.mean(axis=0)
        regions.append(dict(id=index, cells=int(len(cells)), area_m2=round(area, 3),
                            centroid=[round(ox + (c + .5) * resolution, 3), round(oy + (rows - r - .5) * resolution, 3)],
                            contains_seed=index == seed_label, enclosed=index not in border))
    return labels, regions


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--resolution',type=float,default=.1)
    parser.add_argument('--height',type=float,nargs='+',default=[.3],
                        help='slice height(s) in metres; several heights union their slices')
    parser.add_argument('--seed-x',type=float,default=0)
    parser.add_argument('--seed-y',type=float,default=0)
    parser.add_argument('--timeout',type=float,default=180)
    parser.add_argument('--regions',choices=('seed','all'),default='seed',
                        help='seed: only the region connected to the seed is free (plugin default); all: every '
                             'enclosed free region too, each listed in <name>.regions.json')
    args=parser.parse_args()
    if not all(math.isfinite(v) for v in [args.resolution,*args.height,args.seed_x,args.seed_y,args.timeout]) or args.resolution<=0 or args.timeout<=0 or min(args.height)<=0:
        parser.error('Resolution/timeout/heights must be positive and all coordinates finite')
    source=args.world.resolve(strict=True)
    args.output_dir.mkdir(parents=True,exist_ok=True)
    destination=args.output_dir.resolve()
    workspace=Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT','/workspace/molar/robot_lab_runtime'))
    if destination.stat().st_dev!=workspace.stat().st_dev:
        parser.error('Generated maps must be on the workspace SSD')
    run=destination/(source.stem+'-'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    run.mkdir();output=run/source.stem
    report=prepare_mapping_world(source,run/'mapping.sdf',output,args.resolution,args.height,[args.seed_x,args.seed_y])
    environment=dict(os.environ,IGN_PARTITION='mapgen_'+uuid.uuid4().hex)
    environment['GZ_PARTITION']=environment['IGN_PARTITION']
    process=None
    def terminate(_sig,_frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,terminate)
    try:
        with (run/'gazebo.log').open('w') as log:
            process=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--child',str(os.getpid()),
                'ign','gazebo','-s','-r',str(run/'mapping.sdf')],env=environment,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+args.timeout;triggered=False
            while time.monotonic()<deadline and process.poll() is None:
                if not triggered:
                    response=subprocess.run(['ign','service','-s','/gazebo_2Dmap_plugin/generate_map',
                        '--reqtype','ignition.msgs.Empty','--reptype','ignition.msgs.Empty','--timeout','1000','--req',''],
                        env=environment,capture_output=True,text=True,timeout=4)
                    # ign service exits 0 even when discovery/request times
                    # out. Retry until the service actually acknowledges it.
                    triggered=response.returncode==0 and 'timed out' not in (response.stdout+response.stderr).lower()
                if output.with_suffix('.yaml').is_file() and output.with_suffix('.pgm').is_file():break
                time.sleep(.5)
            if not output.with_suffix('.pgm').is_file():raise RuntimeError('Generation did not create a map; inspect '+str(run/'gazebo.log'))
            metadata=yaml.safe_load(output.with_suffix('.yaml').read_text())
            image=np.asarray(Image.open(output.with_suffix('.pgm')))
            report.update(output_yaml=str(output.with_suffix('.yaml')),free_cells=int(np.sum(image==254)),
                          occupied_cells=int(np.sum(image==0)),unknown_cells=int(np.sum(image==205)),shape=list(image.shape),origin=metadata['origin'])
            if report['free_cells']<10:raise RuntimeError('Seed is blocked or the generated map has no free region')
            raw=(run/'mapping.collision-mask').read_bytes();head,body=raw.split(b'\n',1);w,h=map(int,head.split())
            mask=np.frombuffer(body,dtype=np.uint8).reshape(h,w)>0
            if mask.shape!=image.shape:raise RuntimeError('Collision mask and generated grid differ in size')
            hidden=hidden_surfaces(mask,image)
            image=np.where(hidden,0,image).astype(np.uint8)
            labels,regions=free_regions(mask,metadata,[args.seed_x,args.seed_y])
            if args.regions=='all':
                keep=np.isin(labels,[r['id'] for r in regions if r['enclosed'] or r['contains_seed']])
                image=np.where(keep&(image==205),254,image).astype(np.uint8)
            Image.fromarray(image).save(output.with_suffix('.pgm'))
            report.update(free_cells=int(np.sum(image==254)),occupied_cells=int(np.sum(image==0)),
                          unknown_cells=int(np.sum(image==205)),hidden_surface_cells=int(np.sum(hidden)))
            output.with_suffix('.regions.json').write_text(json.dumps(dict(mode=args.regions,regions=regions),indent=2)+'\n')
            report.update(regions_mode=args.regions,regions=len(regions),
                          enclosed_regions=sum(r['enclosed'] for r in regions),
                          seed_region=next((r['id'] for r in regions if r['contains_seed']),None))
            report['artifact_sha256']={suffix:hashlib.sha256(output.with_suffix(suffix).read_bytes()).hexdigest() for suffix in ('.yaml','.pgm')}
            output.with_suffix('.generation.json').write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(report,indent=2),flush=True)
    except KeyboardInterrupt:
        return 130
    finally:
        if process and process.poll() is None:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
    return 0


if __name__=='__main__':
    raise SystemExit(main())
