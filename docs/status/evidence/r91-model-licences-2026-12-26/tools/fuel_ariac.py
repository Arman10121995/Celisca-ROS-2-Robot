"""Compare the untraced factory models and TrolleyBox1 with Fuel's ARIAC models, whatever their name."""
import hashlib,io,json,sys,urllib.parse,urllib.request,zipfile,glob,os,collections
W,REPORT,OUT=sys.argv[1:4]
h=lambda b:hashlib.sha1(b.replace(b'\r\n',b'\n')).hexdigest()
get=lambda u:urllib.request.urlopen(u,timeout=120).read(200_000_000)
R=json.load(open(REPORT)); names=[r['model'] for r in R if r['world']=='factory' and 'error' in r.get('fuel',{})]
local=collections.defaultdict(dict)
for d,_,fs in os.walk(W+'/worlds/factory'):
    q=d.split('/')
    for n in names:
        if n in q:
            for f in fs:
                b=open(d+'/'+f,'rb').read()
                if b: local[n]['/'.join(q[q.index(n)+1:]+[f])]=h(b)
for z in glob.glob(W+'/worlds/hospital/*.zip'):
    with zipfile.ZipFile(z) as Z:
        for i in Z.infolist():
            if '/TrolleyBox1/' in i.filename and i.file_size: local['TrolleyBox1'][i.filename.split('/TrolleyBox1/')[1]]=h(Z.read(i))
cand={}
for q in ('ariac','TrolleyBox1'):
    for p in range(1,8):
        try: L=json.loads(get(f'https://fuel.gazebosim.org/1.0/models?per_page=100&page={p}&q={q}')) or []
        except Exception: break
        for m in L:
            if m['owner'].lower()=='openrobotics' and (q in m['name'].lower() or q==m['name']): cand[m['name']]=m['license_name']
        if len(L)<100: break
print(sorted(cand)); have={}
for n,l in cand.items():
    for v in range(1,8):
        try: b=get(f'https://fuel.gazebosim.org/1.0/OpenRobotics/models/{urllib.parse.quote(n)}/{v}/{urllib.parse.quote(n)}.zip')
        except Exception: break
        with zipfile.ZipFile(io.BytesIO(b)) as Z: have[n,v]={h(Z.read(i)) for i in Z.infolist() if not i.is_dir()}
res={}
for m,fs in local.items():
    (n,v),s=max(have.items(),key=lambda k:sum(x in k[1] for x in fs.values()))
    if not any(x in s for x in fs.values()): res[m]=dict(fuel=None,files=len(fs)); print(m,None); continue
    res[m]=dict(fuel=n,version=v,licence=cand[n],files=len(fs),different=[p for p,x in fs.items() if x not in s]); print(m,res[m])
json.dump(res,open(OUT,'w'),indent=1)
