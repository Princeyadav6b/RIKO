"""visual STL per link for the training model (ROS frame, metres, link origin): rlmesh.py <out dir>"""
import json,sys,numpy as np,trimesh,fast_simplification as fs
from pathlib import Path
O=Path(sys.argv[1]); O.mkdir(parents=True,exist_ok=True); reg=json.load(open('/tmp/body/reg.json')); K=json.load(open('/tmp/body/kin.json')); R=np.array([[0,-1,0],[1,0,0],[0,0,1.]])
def home(l):
    b,s=(l[:-2],l[-2:]) if l[-2:] in('_L','_R') else (l,'')
    if l=='jaw': return 'head'
    if b=='torso': return 'torso'
    if b=='pelvis0': return 'pelvis'
    if b[:-1] in('crank','rod'): return 'shin'+s
    return l
G={}
for r in reg:
    h=home(r['link'])
    if r['group'] in('gear','compute','power','thermal') and h in('torso','pelvis','thigh_L','thigh_R','shin_L','shin_R','hip_roll_L','hip_roll_R','head') and 'grille' not in r['name']: continue
    if r['group']=='servo' and h=='head': continue
    d=np.load(f"/tmp/body/m/{r['name']}.npz")
    if h and len(d['f']) and not any(q in r['name'] for q in('screw','bolt','bearing','lash','fastener','head_mask','gasket','lip_upper','lip_lower')) and np.ptp(d['v'],0).max()>12: m=trimesh.Trimesh(np.round(d['v'],1),d['f']); m.update_faces(m.nondegenerate_faces()); G.setdefault((h,'' if sum(r['color'])>1.0 else '_dark'),[]).append((r['group'],m))
tot=0
TA={}
for (h,_),L in G.items(): TA[h]=TA.get(h,0)+sum(m.area*(2. if g in('cover','skin') else 1.) for g,m in L)
for (h,sx),L in sorted(G.items()):
    cap={'torso':18000,'head':24000,'pelvis':8000}.get(h,9000 if h[:4] in('shin','thig','hip_') else 6000); w=np.array([m.area*(2. if g in('cover','skin') else 1.) for g,m in L]); w/=TA[h]; V=[]
    for (g,m),q in zip(L,w):
        t=max(24,int(cap*q)); 
        for a in(4,7,9):
            if len(m.faces)>t*1.15:
                v,f=fs.simplify(m.vertices.astype(np.float32),m.faces.astype(np.int32),target_reduction=1-t/len(m.faces),agg=a); m=trimesh.Trimesh(v,f)
        if len(m.faces): V.append(m)
    m=trimesh.util.concatenate(V); o=np.array([0,30,870.]) if h=='pelvis' else np.array(K[h][1],float); m.vertices=(m.vertices-o)@R.T/1000; m.export(O/f'{h}{sx}.stl'); tot+=len(m.faces); print(h+sx,len(m.faces),m.bounds.round(3).tolist())
print('total faces',tot)
