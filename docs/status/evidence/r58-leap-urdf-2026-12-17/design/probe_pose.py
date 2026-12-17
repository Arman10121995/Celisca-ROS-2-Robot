"""World positions of the LEAP fingertips and palm at a pose (bench, lift 0), for choosing search ranges."""
import json, sys, design, pybullet as p
p.connect(p.DIRECT); s = design.load('leap_bench')
r = p.loadURDF(str(s['path']), useFixedBase=True)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
link = {p.getJointInfo(r, i)[12].decode(): i for i in range(p.getNumJoints(r))}
pose = dict(s['cfg']['home'], hand_lift=0., **json.loads(sys.argv[1]))
for n, v in pose.items(): p.resetJointState(r, idx[n], v)
out = {n: [round(c, 3) for c in p.getLinkState(r, link[n])[4]] for n in
       ('palm_lower', 'mcp_joint_2', 'pip_2', 'dip_2', 'middle_tip_head', 'thumb_temp_base', 'thumb_pip', 'thumb_dip', 'thumb_tip_head')}
print(json.dumps(out))
