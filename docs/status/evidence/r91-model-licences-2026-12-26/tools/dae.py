"""Compare COLLADA vertex positions of a dataset mesh with an upstream candidate."""
import subprocess,sys,re,hashlib
import xml.etree.ElementTree as E
def blob(r,ref,p): return subprocess.run(['git','-C',r,'show',f'{ref}:{p}'],capture_output=True).stdout
def pos(b):
    b=re.sub(rb'xmlns="[^"]*"',b'',b,1); t=E.fromstring(b); out=[]
    for g in t.iter('geometry'):
        ids={i.get('source')[1:] for v in g.iter('vertices') for i in v.iter('input') if i.get('semantic')=='POSITION'}
        for s in g.iter('source'):
            if s.get('id') in ids:
                f=[float(x) for x in (s.find('float_array').text or '').split()]
                out+= [tuple(round(x,5) for x in f[i:i+3]) for i in range(0,len(f),3)]
    return set(out)
D=sys.argv[1]
for a in sys.argv[2:]:
    p,r,ref,q=a.split(',')
    x,y=blob(D,'HEAD',p),blob(r,ref,q)
    if not y: print(p,'no upstream',q); continue
    if x.replace(b'\r',b'')==y.replace(b'\r',b''): print(p,'same but line ends'); continue
    A,B=pos(x),pos(y); print(p.split('/',3)[3],len(A),len(B),'shared positions',len(A&B))
