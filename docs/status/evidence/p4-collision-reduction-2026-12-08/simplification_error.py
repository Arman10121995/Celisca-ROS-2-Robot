import sys, time, numpy as np, fast_simplification, open3d as o3d, trimesh
sys.path.insert(0,'/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_utils')
from robot_lab_utils.mesh_assets import load_indexed_mesh, stage_world_mesh
from robot_lab_utils.planar_mesh import cached_retriangulation
src=sys.argv[1]
v,f=load_indexed_mesh(stage_world_mesh(src, mujoco_format=True)); v,f=cached_retriangulation(v,f)
v=v.astype(np.float32); f=f.astype(np.int32)
def scene(v,f):
    s=o3d.t.geometry.RaycastingScene(); s.add_triangles(o3d.core.Tensor(np.ascontiguousarray(v,dtype=np.float32)), o3d.core.Tensor(np.ascontiguousarray(f,dtype=np.uint32))); return s
orig=scene(v,f)
def sample(v,f,n=200000):
    m=trimesh.Trimesh(v,f,process=False); p,_=trimesh.sample.sample_surface_even(m,n) if False else trimesh.sample.sample_surface(m,n); return p.astype(np.float32)
po=sample(v,f)
print('orig faces',len(f),'verts',len(v))
for red in (0.3,0.5,0.7,0.8,0.9):
    t=time.time(); v2,f2=fast_simplification.simplify(v,f,target_reduction=red, agg=7); 
    s2=scene(v2.astype(np.float32),f2.astype(np.int32))
    d1=s2.compute_distance(o3d.core.Tensor(po)).numpy()        # original surface -> simplified
    d2=orig.compute_distance(o3d.core.Tensor(sample(v2,f2))).numpy()  # simplified -> original
    print('red %.1f faces %d verts %d  max dev %.4f / %.4f  p99.9 %.4f  %.1fs'%(red,len(f2),len(v2),d1.max(),d2.max(),np.percentile(np.r_[d1,d2],99.9),time.time()-t))
