"""At which tilt does a box without a material slide off a heightmap terrain on Isaac?

    python.sh ramp_probe.py OUT.json ISAAC_RUNTIME.py

Terrain meshes come from the lab's own _add_world_shapes: one row without a declared friction, one with
friction 1. A 10 kg box of 0.3 m rests on each; it slides once tan(tilt) exceeds the friction of the pair.
"""
import importlib.util, json, math, struct, sys, tempfile
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
TILTS = (18, 22, 25, 28, 32, 35, 38, 42, 46)
out = {}
try:
    import numpy as np
    import isaacsim.core.utils.stage as stage_utils
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCuboid
    spec = importlib.util.spec_from_file_location('isaac_runtime_probe', sys.argv[2])
    runtime = importlib.util.module_from_spec(spec); spec.loader.exec_module(runtime)
    corners = [(-3, -1, 0), (3, -1, 0), (3, 1, 0), (-3, 1, 0)]
    stl = tempfile.NamedTemporaryFile(suffix='.stl', delete=False)
    stl.write(b'\0' * 80 + struct.pack('<I', 2))
    for tri in ((0, 1, 2), (0, 2, 3)):
        stl.write(struct.pack('<12fH', 0, 0, 1, *[v for i in tri for v in corners[i]], 0))
    stl.close()
    stage_utils.create_new_stage()
    shapes, boxes = [], []
    world = World(physics_dt=1. / 200., stage_units_in_meters=1.0)
    for row, mu in enumerate((None, 1.0)):
        for column, tilt in enumerate(TILTS):
            angle = math.radians(tilt); q = [math.cos(angle / 2), 0., math.sin(angle / 2), 0.]
            centre = np.array([row * 12., column * 4., 5.])
            shape = dict(type='mesh', source_geometry='heightmap', model='ramp', mesh=stl.name, scale=[1., 1., 1.],
                         position=centre.tolist(), orientation=q)
            if mu is not None:
                shape['mu'] = mu
            shapes.append(shape)
            normal = np.array([math.sin(angle), 0., math.cos(angle)])
            boxes.append((mu, tilt, world.scene.add(DynamicCuboid(
                prim_path='/World/box_%d_%d' % (row, column), name='box_%d_%d' % (row, column),
                position=centre + normal * .151, orientation=np.array(q), scale=np.array([.3, .3, .3]), mass=10.))))
            # DynamicCuboid brings its own material; a robot's foot has none.
            from pxr import UsdShade
            UsdShade.MaterialBindingAPI(boxes[-1][2].prim).UnbindAllBindings()
    runtime._add_world_shapes(stage_utils.get_current_stage(), shapes)
    world.reset()
    for _ in range(100):
        world.step(render=False)
    start = [b.get_world_pose()[0].copy() for _, _, b in boxes]
    for _ in range(200):
        world.step(render=False)
    for (mu, tilt, box), at in zip(boxes, start):
        moved = float(np.linalg.norm(box.get_world_pose()[0] - at))
        out.setdefault('no friction declared' if mu is None else 'friction %g declared' % mu, []).append(
            dict(tilt_deg=tilt, tan=round(math.tan(math.radians(tilt)), 3), moved_m=round(moved, 4), slides=moved > .02))
except Exception:
    import traceback
    out['error'] = traceback.format_exc()
json.dump(out, open(sys.argv[1], 'w'), indent=1)
app.close()
