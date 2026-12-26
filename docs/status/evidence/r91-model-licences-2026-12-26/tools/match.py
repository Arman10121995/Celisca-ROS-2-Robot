"""Match a dataset's git blobs with the blobs of upstream repositories."""
import json,subprocess,sys,os,urllib.request,collections
D,OUT=sys.argv[1:3]
UP=dict(l.split('=') for l in sys.argv[3:])  # folder=owner/repo[@ref][+owner/repo...]
rows=[l.split(None,3) for l in subprocess.run(['git','-C',D,'ls-tree','-r','HEAD','urdfs/robots'],capture_output=True,text=True).stdout.splitlines()]
files=collections.defaultdict(dict)
for _,_,sha,p in rows: files[p.split('/')[2]][p]=sha
def get(u):
    with urllib.request.urlopen(urllib.request.Request(u,headers={'User-Agent':'licence-check'}),timeout=60) as r: return json.load(r)
def tree(rr):
    r,_,ref=rr.partition('@'); f=OUT+'/'+rr.replace('/','__')+'.json'
    if not os.path.exists(f):
        try:
            ref=ref or get('https://api.github.com/repos/'+r)['default_branch']
            c=get(f'https://api.github.com/repos/{r}/commits/{ref}')['sha']
            t=get(f'https://api.github.com/repos/{r}/git/trees/{c}?recursive=1'); t['commit']=c
        except Exception as e: print(rr,'ERR',e); return None
        json.dump(t,open(f,'w'))
    return json.load(open(f))
for k,v in UP.items():
    mine=files[k]; mesh={p:s for p,s in mine.items() if p.lower().endswith(('.stl','.dae','.obj','.png','.jpg','.tif','.tga','.mtl','.ply'))}
    left=dict(mesh)
    for rr in v.split('+'):
        t=tree(rr)
        if not t: continue
        shas={e['sha']:e['path'] for e in t['tree'] if e['type']=='blob'}
        hit={p for p,s in mesh.items() if s in shas}; [left.pop(p,None) for p in hit]
        lic=[e['path'] for e in t['tree'] if any(w in e['path'].lower().rsplit('/',1)[-1] for w in('licen','copying','notice'))][:6]
        print(f"{k}: {rr}@{t['commit'][:8]} trunc={t['truncated']} meshes {len(hit)}/{len(mesh)} all {sum(s in shas for s in mine.values())}/{len(mine)} lic {lic}")
        if hit: p=sorted(hit)[0]; print('   e.g.',p,'<-',shas[mesh[p]])
    if left: print('   unmatched',len(left),sorted(left)[:4])
