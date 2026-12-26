"""Drill every bracket with the real RobStride bolt pattern (run after head.py, before tess.py). Writes /tmp/body/screws.json"""
import json, collections; from lib import *; from tess import load
M=json.load(open('/tmp/body/mates.json')); R=json.load(open('/tmp/body/reg.json')); same=lambda l:{'pelvis0':'pelvis','pelvis0_L':'pelvis','torso_L':'torso'}.get(l,l); B={}; CUT=collections.defaultdict(list); scr=[]
def bb(n):
    if n not in B: b=load(n).BoundingBox(); B[n]=((b.xmin,b.ymin,b.zmin),(b.xmax,b.ymax,b.zmax))
    return B[n]
for n,m in M.items():
    P=PAT[m['k']]; sfx='_L' if m['mirror'] else ''; fh=MOTOR[m['k']][1]
    for side,lk,pa,z0,z1 in(('output',m['olink'],P['F'],-.3,24.),('front',m['hlink'],P['M'],-fh-.1,-fh+9.),('rear',m['hlink'],P['B'],(P['B'] or [0]*5)[4]-9.,(P['B'] or [0]*5)[4]-.05)):
        if not pa: continue
        t=val(place(pat(pa[0],pa[1],pa[3],z0,z1),m['o'],m['z'],m['x'])); b=t.BoundingBox(); lk=same(lk)+(sfx if not same(lk).startswith(('pelvis','torso')) else ''); hit=[]
        for r in R:
            if r['group']!='frame' or same(r['link'])!=lk or r['name'].startswith(('bolts','bearing','head_')) or r['name'].endswith('_R') : continue
            lo,hi=bb(r['name'])
            if lo[0]>b.xmax or hi[0]<b.xmin or lo[1]>b.ymax or hi[1]<b.ymin or lo[2]>b.zmax or hi[2]<b.zmin: continue
            s=load(r['name']); v=s.intersect(t).Volume()
            if v>1: CUT[r['name']].append(t); hit.append((r['name'],round(v)))
            else:
                g=val(place(pat(pa[0],pa[1],pa[3]+2.4,z0,z1),m['o'],m['z'],m['x']))
                if s.intersect(g).Volume()>20: hit.append((r['name'],'ready'))
        size={3.3:'M4',4.2:'M5',2.5:'M3'}[pa[2]]; scr.append(dict(motor=n,type=m['k'],side=side,n=len(pa[1]),size=size,pcd=pa[0],both=m['mirror'],parts=[h[0] for h in hit])); print('%-12s %-5s %-6s %2d x %s PCD %-5s %s'%(n,m['k'],side,len(pa[1]),size,pa[0],hit))
for n,T in CUT.items():
    s=load(n); v0=s.Volume()
    for t in T: s=s.cut(t)
    s=max(s.Solids(),key=lambda q:q.Volume()) if len(s.Solids())>1 else s; assert s.isValid(),n
    for r in R:
        if r['name'] in(n,n[:-1]+'R' if n.endswith('_L') else n): r['mass']*=s.Volume()/v0; r['vol']=s.Volume()/1000
    s.exportBrep(Q+n+'.brep')
    if n.endswith('_L') and (n[:-1]+'R') in [r['name'] for r in R]: s.mirror('YZ',(0,0,0)).exportBrep(Q+n[:-1]+'R.brep')
json.dump(R,open('/tmp/body/reg.json','w')); json.dump(scr,open('/tmp/body/screws.json','w'),indent=1); print(len(CUT),'brackets drilled')
