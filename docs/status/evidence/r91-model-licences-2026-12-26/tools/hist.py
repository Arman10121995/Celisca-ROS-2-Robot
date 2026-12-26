"""Match dataset blobs with every blob in the history of blobless clones."""
import subprocess,sys,os
D,G=sys.argv[1:3]
run=lambda *a:subprocess.run(a,capture_output=True,text=True,errors='replace').stdout
rows=[l.split(None,3) for l in run('git','-C',D,'ls-tree','-r','HEAD','urdfs/robots').splitlines()]
clones={}
for a in sys.argv[3:]:
    k,v=a.split('='); mesh={p:s for _,_,s,p in rows if p.split('/')[2]==k and p.lower().endswith(('.stl','.dae','.obj','.png','.jpg'))}
    left=dict(mesh)
    for n in v.split('+'):
        if n not in clones:
            m={}; c=None
            for l in run('git','-C',G+'/'+n,'log','--all','--raw','--no-abbrev','--no-renames','--format=C %h %cs').splitlines():
                if l.startswith('C '): c=l[2:]
                elif l.startswith(':'):
                    f,p=l.split('\t',1); m.setdefault(f.split()[3],(p,c))
            clones[n]=m
        hit={p:clones[n][s] for p,s in mesh.items() if s in clones[n]}
        for p in hit: left.pop(p,None)
        print(f'{k}: {n} {len(hit)}/{len(mesh)}', *(sorted({(p,)+q for p,q in hit.items()})[:1]))
    print('   unmatched',len(left),[p.split('/',3)[3] for p in sorted(left)][:7])
