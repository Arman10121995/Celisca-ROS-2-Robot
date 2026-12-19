"""World-frame bounds of every collision prim of a URDF imported by Isaac 6.0 (zero pose), as JSON."""
import json, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
out = {}
try:
    from isaacsim.asset.importer.urdf import URDFImporterConfig, URDFImporter
    import isaacsim.core.utils.stage as stage_utils
    from pxr import Usd, UsdGeom, UsdPhysics
    cfg = URDFImporterConfig(urdf_path=sys.argv[1]); cfg.merge_fixed_joints = False; cfg.fix_base = True
    stage_utils.add_reference_to_stage(URDFImporter(cfg).import_urdf(), "/World")
    stage = stage_utils.get_current_stage()
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render])
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if "_tip" in str(prim.GetPath()) or "fingertip" in str(prim.GetPath()):
            out.setdefault("tip_prims", []).append([str(prim.GetPath()), prim.GetTypeName(), [s for s in prim.GetAppliedSchemas()], prim.IsInstance(), prim.IsInstanceProxy()])
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            approx = prim.GetAttribute('physics:approximation').Get() if prim.HasAttribute('physics:approximation') else None
            offsets = {a.GetName(): a.Get() for a in prim.GetAttributes() if 'Offset' in a.GetName()}
            out[str(prim.GetPath())] = dict(type=prim.GetTypeName(), min=list(box.GetMin()), max=list(box.GetMax()),
                                            approximation=str(approx), offsets={k: (None if v is None else float(v)) for k, v in offsets.items()})
except Exception as exc:
    import traceback; out['error'] = traceback.format_exc()
open(sys.argv[2], 'w').write(json.dumps(out, indent=1))
app.close()
