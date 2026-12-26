"""Interference check on exact solids (left side + centre). prints overlaps > thr mm3"""
from tess import load; import json, numpy as np, sys, itertools
reg=json.load(open('/tmp/body/reg.json')); only=sys.argv[2] if len(sys.argv)>2 else ''; thr=float(sys.argv[1]) if len(sys.argv)>1 else 30
P=[r for r in reg if not r['name'].endswith('_R') and not r['name'].startswith('plug_') and r['group'] not in('wire',)]
S={r['name']:load(r['name']) for r in P}; B={}
sol={}
for n,s in S.items():
    L=[(x,x.BoundingBox()) for x in s.Solids()]; sol[n]=L; b=s.BoundingBox(); B[n]=(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)
ov=lambda a,b:all(a[i]<b[i+1]-.05 and b[i]<a[i+1]-.05 for i in(0,2,4)); bb=lambda b:(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)
bad=[]
for a,b in itertools.combinations(P,2):
    if only and not (a['name'].startswith(only) or b['name'].startswith(only)): continue
    if not ov(B[a['name']],B[b['name']]) or (a.get('mesh') and b.get('mesh')): continue
    v=0
    for s,p in sol[a['name']]:
        for t,q in sol[b['name']]:
            if ov(bb(p),bb(q)):
                try: v+=s.intersect(t).Volume()
                except Exception as e: pass
    if v>thr: bad.append((round(v),a['name'],b['name'],a['link']+'/'+b['link']))
for x in sorted(bad,reverse=True): print(*x)
print('pairs over',thr,':',len(bad))
