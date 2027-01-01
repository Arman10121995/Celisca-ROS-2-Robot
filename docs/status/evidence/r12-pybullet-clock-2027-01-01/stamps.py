"""Share of 20 ms periods in which a grid timer would be skipped, from recorded /odom/ground_truth stamps."""
import glob, sqlite3, struct, sys, collections
for d in sys.argv[1:]:
    for f in sorted(glob.glob(d+'/*.db3'))[:1]:
        c=sqlite3.connect('file:%s?mode=ro'%f,uri=True); ids={n:i for i,n in c.execute('select id,name from topics')}
        if '/odom/ground_truth' not in ids: print(d,'no topic',list(ids)[:8]); continue
        t=[s*10**9+n for s,n in (struct.unpack_from('<iI',b,4) for b, in c.execute('select data from messages where topic_id=? order by timestamp',(ids['/odom/ground_truth'],)))]
        gaps=collections.Counter(round((b-a)/1e6,1) for a,b in zip(t,t[1:])); 
        nxt=(t[0]//20_000_000+1)*20_000_000; hist=collections.Counter()
        for x in t[1:]:
            k=0
            while nxt<=x: k+=1; nxt+=20_000_000
            hist[min(k,3)]+=1
        short=sum(1 for x in t if x%1000000>500000)/len(t)
        print(d.split('/')[-1][:58],len(t),'gaps ms',gaps.most_common(3),'ticks',dict(sorted(hist.items())),'short %.2f'%short)
