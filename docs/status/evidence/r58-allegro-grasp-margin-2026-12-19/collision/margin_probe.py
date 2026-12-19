"""Rest height of a convex mesh in PyBullet: default collision margin against margin 0 (true surface)."""
import json, sys, tempfile
import pybullet as p
obj = sys.argv[1]
urdf = '''<robot name="tip"><link name="tip"><inertial><mass value="0.05"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial>
<collision><geometry><mesh filename="%s"/></geometry></collision></link></robot>''' % obj
path = tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False); path.write(urdf); path.close()
p.connect(p.DIRECT)
out = {}
for label, margin in (('default', None), ('margin_0', 0.)):
    p.resetSimulation(); p.setGravity(0, 0, -9.81)
    p.createMultiBody(0, p.createCollisionShape(p.GEOM_PLANE))
    body = p.loadURDF(path.name, [0, 0, .05], flags=p.URDF_USE_INERTIA_FROM_FILE)
    if margin is not None:
        p.changeDynamics(body, -1, collisionMargin=margin)
    for _ in range(960):
        p.stepSimulation()
    z = p.getBasePositionAndOrientation(body)[0][2]
    lo, hi = p.getAABB(body)
    out[label] = dict(rest_z_of_mesh_origin=round(z, 4), mesh_bottom_should_rest_at_z=0, mesh_min_z=-0.011,
                      gap_mm=round((z - 0.011)*1000, 2), aabb_size=[round(h-l, 4) for l, h in zip(lo, hi)],
                      margin=p.getCollisionShapeData(body, -1) and None)
print(json.dumps(out, indent=1))
