"""Independent check: wire centre-line vs true mesh distance (trimesh proximity), reports penetration depth"""
import json, numpy as np, trimesh, sys; from wires_mesh import load
from scipy.spatial import cKDTree
reg=[r for r in json.load(open('/tmp/body/reg.json')) if r['group']!='wire' and not r['name'].startswith('plug_')]
M=[]
for r in reg:
    d=np.load('/tmp/body/m/'+r['name']+'.npz')
    if len(d['f']): M.append((r['name'],trimesh.Trimesh(d['v'],d['f'],process=False)))
bad=[]
for w in load():
    P=np.array(w['pts']); r=w['od']/2; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; k=(l>r+9)&(l<l[-1]-r-9); P=P[k]
    if not len(P): continue
    lo,hi=P.min(0)-r,P.max(0)+r; worst=(9,'')
    for n,m in M:
        b=m.bounds
        if np.any(b[1]<lo) or np.any(b[0]>hi): continue
        q=P[np.all((P>b[0]-r)&(P<b[1]+r),1)]
        if not len(q): continue
        _,d,_=trimesh.proximity.closest_point(m,q); i=d.argmin()
        if d[i]-r<worst[0]: worst=(d[i]-r,n,q[i].round().astype(int).tolist())
    if worst[0]<-.25: bad.append((round(float(worst[0]),2),w['name'],*worst[1:]))
for b in sorted(bad)[:40]: print(*b)
print('wires touching a part by >0.25 mm:',len(bad),'of',len(load()))
