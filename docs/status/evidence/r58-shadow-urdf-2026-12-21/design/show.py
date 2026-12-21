import json,sys
for l in open(sys.argv[1]):
    r=json.loads(l); print(r['kw'], r.get('failed',r.get('error')), 'rise',r.get('rise'),'shift',r.get('grasp_shift'),'tilt',r.get('hold_tilt'),'rel',r.get('release'), sorted(r.get('touch',{}).items()))
