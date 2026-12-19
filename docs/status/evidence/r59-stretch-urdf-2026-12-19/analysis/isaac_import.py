import sys, traceback
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
try:
    from isaacsim.asset.importer.urdf import URDFImporterConfig, URDFImporter
    cfg = URDFImporterConfig(urdf_path=sys.argv[1])
    cfg.merge_fixed_joints = False
    cfg.fix_base = False
    cfg.joint_drive_type = "force"
    print("USD:", URDFImporter(cfg).import_urdf(), flush=True)
except Exception:
    traceback.print_exc()
    sys.stdout.flush()
app.close()
