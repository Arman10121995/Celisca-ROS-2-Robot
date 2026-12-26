"""Match every file inside the dataset's archives with the AWS worlds' blobs."""
import zipfile,sys,hashlib,glob,os,subprocess,collections
W=sys.argv[1]; B={}
for r in sys.argv[2:]:
    for l in subprocess.run(['git','-C',r,'log','--all','--raw','--no-abbrev','--no-renames','--format='],capture_output=True,text=True,errors='replace').stdout.splitlines():
        if l.startswith(':'): f,p=l.split('\t',1); B.setdefault(f.split()[3],(r,p))
def sha(b): return hashlib.sha1(b'blob %d\0'%len(b)+b).hexdigest()
for z in sorted(glob.glob(W+'/**/*.zip',recursive=True)):
    c=collections.Counter(); miss=collections.Counter(); lic=[]
    with zipfile.ZipFile(z) as Z:
        for i in Z.infolist():
            if i.is_dir() or i.file_size>80e6: continue
            b=Z.read(i); h=B.get(sha(b)); 
            if any(w in i.filename.lower().rsplit('/',1)[-1] for w in('licen','notice')): lic.append(i.filename)
            if h: c[h[0]]+=1
            else: miss['/'.join(i.filename.split('/')[:3])]+=1
    print(os.path.relpath(z,W),dict(c),'unmatched',sum(miss.values()),miss.most_common(5),lic[:3])
