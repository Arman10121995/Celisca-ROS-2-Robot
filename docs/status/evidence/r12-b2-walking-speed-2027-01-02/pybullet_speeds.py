#!/usr/bin/env python3
"""Deployed B2 policy on Bullet: forward speed for commands from 0.40 to 0.60 m/s, up and down gentle slopes.

    pybullet_speeds.py OUT.json    uses walk_probe.py's run; negative slopes are walked downhill
"""
import json, os, sys, tempfile
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'r12-pybullet-walking-2027-01-01'))
import walk_probe as w

policy = Path(get_package_share_directory('robot_lab_adapter')) / 'policies/rl_sar/b2_robot_lab'
contract = w.PolicyContract.load(str(policy))
profile = w.robot_profiles()[contract.source['profile']]
source = os.path.join(get_package_share_directory(profile['package']), profile['xacro'])
urdf = w._xacro_to_urdf(source)
urdf = w._absolutize_mesh_paths(w._rewrite_package_uris(urdf, w._package_map(urdf)), os.path.dirname(source))
urdf = w._strip_gazebo_tags(w.bullet_source_mass(urdf)[0])
rows = []
with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
    f.write(urdf)
try:
    for slope in (-10., -4., 0., 4., 10.):
        for speed in (.4, .45, .5, .55, .6):
            row = w.run(contract, str(policy / 'policy.onnx'), f.name, (speed, 0, 0), 500, slope, 1.)
            rows.append(dict(slope_deg=slope, command=speed, forward=row['mean'] and row['mean'][0], fell_s=row['fell_s']))
            print(rows[-1], flush=True)
finally:
    os.unlink(f.name)
Path(sys.argv[1]).write_text(json.dumps(rows, indent=1) + '\n')
