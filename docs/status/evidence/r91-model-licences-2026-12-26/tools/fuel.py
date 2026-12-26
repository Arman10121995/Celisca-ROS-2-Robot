"""Compare the models found by name on Gazebo Fuel with the files of every published version."""
import collections,hashlib,io,json,sys,urllib.parse,urllib.request,zipfile,glob
W,REPORT,OUT=sys.argv[1:4]
names={r['model']:r for r in json.load(open(REPORT)) if r['world']=='hospital' and r.get('fuel',{}).get('version')}
h=lambda b:hashlib.sha1(b.replace(b'\r\n',b'\n')).hexdigest()
local=collections.defaultdict(dict)
for z in sorted(glob.glob(W+'/worlds/hospital/*.zip')):
    with zipfile.ZipFile(z) as Z:
        for i in Z.infolist():
            q=i.filename.split('/')
            j=q.index('models') if 'models' in q else (0 if q[0].startswith('models_part') else None)
            if j is None or i.is_dir() or not i.file_size or len(q)<=j+2 or q[j+1] not in names: continue
            local[q[j+1]]['/'.join(q[j+2:])]=h(Z.read(i))
res={}
for n,r in names.items():
    best=None
    for v in range(r['fuel']['version'],0,-1):
        u=f'https://fuel.gazebosim.org/1.0/OpenRobotics/models/{urllib.parse.quote(n)}/{v}/{urllib.parse.quote(n)}.zip'
        try:
            with urllib.request.urlopen(u,timeout=120) as f: b=f.read(200_000_000)
            with zipfile.ZipFile(io.BytesIO(b)) as Z: have={h(Z.read(i)) for i in Z.infolist() if not i.is_dir() and i.file_size<100_000_000}
        except Exception as e: best=best or dict(error=str(e)); continue
        miss=[p for p,s in local[n].items() if s not in have]
        if best is None or 'error' in best or len(miss)<len(best['different']): best=dict(version=v,files=len(local[n]),different=miss)
        if not miss: break
    res[n]=dict(licence=r['fuel']['licence'],**best); print(n,res[n].get('version'),res[n].get('files'),res[n].get('different',res[n].get('error')),flush=True)
json.dump(res,open(OUT,'w'),indent=1)
