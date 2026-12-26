"""debug: plan sections of the chest with wires"""
import json,sys,numpy as np,trimesh,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
W=json.load(open('/tmp/body/wires_body.json')); reg=json.load(open('/tmp/body/reg.json')); f,A=plt.subplots(2,2,figsize=(20,15)); col=plt.cm.tab20.colors
def draw(a,ax,v,lim):
    o=[(1,2),(0,2),(0,1)][ax]; k=0
    for r in reg:
        if r['link'] not in('torso','torso_L','torso_R','neck_yaw'): continue
        d=np.load(f"/tmp/body/m/{r['name']}.npz"); m=trimesh.Trimesh(d['v'],d['f'],process=False)
        if m.bounds[0][ax]>v or m.bounds[1][ax]<v: continue
        n=[0,0,0]; n[ax]=1; p=[0,0,0]; p[ax]=v; s=trimesh.intersections.mesh_plane(m,n,p)
        if not len(s): continue
        for i,q in enumerate(s): a.plot(q[:,o[0]],q[:,o[1]],color=col[k%20],lw=1,label=r['name'] if i==0 else None)
        k+=1
    for w in W:
        p=np.array(w['pts'])
        for i in np.where((p[:-1,ax]-v)*(p[1:,ax]-v)<=0)[0]:
            if lim[0]<p[i,o[0]]<lim[1] and lim[2]<p[i,o[1]]<lim[3]: a.plot(p[i,o[0]],p[i,o[1]],'k.',ms=5); a.text(p[i,o[0]],p[i,o[1]],w['name'].replace('Left','L').replace('Right','R')[:22],fontsize=5)
    a.set_xlim(*lim[:2]); a.set_ylim(*lim[2:]); a.set_aspect('equal'); a.legend(fontsize=6,loc='upper left'); a.set_title(f'axis{ax}={v}'); a.grid(alpha=.3)
for a,z in zip(A.flat,map(float,sys.argv[1:5])): draw(a,2,z,(-160,160,-120,170))
plt.tight_layout(); plt.savefig('/var/tmp/v2/sec.png',dpi=75)
