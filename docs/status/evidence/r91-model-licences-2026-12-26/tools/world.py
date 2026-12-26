"""Trace each model of the world dataset: by content to known repositories, else by name to Gazebo Fuel."""
import zipfile,sys,hashlib,glob,os,subprocess,collections,json,urllib.request,urllib.parse
W,OUT=sys.argv[1:3]; B={}
for r in sys.argv[3:]:
    for l in subprocess.run(['git','-C',r,'log','--all','--raw','--no-abbrev','--no-renames','--format='],capture_output=True,text=True,errors='replace').stdout.splitlines():
        if l.startswith(':'): f,p=l.split('\t',1); B.setdefault(f.split()[3],set()).add(r)
sha=lambda b:hashlib.sha1(b'blob %d\0'%len(b)+b).hexdigest()
F=collections.defaultdict(list)
def add(world,path,b):
    if not b: return
    q=path.split('/'); i=q.index('models') if 'models' in q else (0 if q[0].startswith('models_part') else None)
    F[(world,q[i+1] if i is not None and len(q)>i+2 else '(world files)')].append((path,sha(b)))
for z in sorted(glob.glob(W+'/worlds/*/*.zip')):
    with zipfile.ZipFile(z) as Z:
        for i in Z.infolist():
            if not i.is_dir() and i.file_size<80e6: add(z.split('/')[-2],i.filename,Z.read(i))
for w in ('factory','experiment_rooms','dynamic_world'):
    for d,_,fs in os.walk(f'{W}/worlds/{w}'):
        for f in fs: p=d+'/'+f; add(w,os.path.relpath(p,f'{W}/worlds/{w}'),open(p,'rb').read())
def fuel(n):
    for o in ('OpenRobotics','openrobotics'):
        try:
            with urllib.request.urlopen(f'https://fuel.gazebosim.org/1.0/{o}/models/{urllib.parse.quote(n)}',timeout=30) as r: d=json.load(r); return dict(licence=d.get('license_name'),url=d.get('license_url'),version=d.get('version'))
        except Exception as e: err=str(e)
    return dict(error=err)
res=[]
for (w,m),fs in sorted(F.items()):
    c=collections.Counter(r for _,s in fs for r in B.get(s,())); un=sum(s not in B for _,s in fs)
    r=dict(world=w,model=m,files=len(fs),known={k:v for k,v in c.most_common(3)},unknown=un)
    if m!='(world files)' and un>len(fs)/2: r['fuel']=fuel(m)
    res.append(r)
json.dump(res,open(OUT,'w'),indent=1)
t=collections.defaultdict(list)
for r in res: t[(r['world'],next(iter(r['known']),'-') if r['unknown']<=r['files']/2 else 'fuel: '+str(r.get('fuel')))].append(r['model'])
for k,v in t.items(): print(k,len(v),v[:9])
