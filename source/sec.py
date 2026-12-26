"""plan/side sections of the whole robot with wires: sec.py out.png axis v x0 x1 y0 y1 [axis v ...]"""
import json,sys,numpy as np,trimesh,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
W=json.load(open('/tmp/body/wires_body.json')); reg=json.load(open('/tmp/body/reg.json')); a=sys.argv[2:]; J=[tuple(map(float,a[i:i+6])) for i in range(0,len(a),6)]; c=min(3,len(J)); f,A=plt.subplots((len(J)+c-1)//c,c,figsize=(9*c,9*((len(J)+c-1)//c)),squeeze=False); col=plt.cm.tab20.colors
for a,(ax,v,*lim) in zip(A.flat,J):
    ax=int(ax); o=[(1,2),(0,2),(0,1)][ax]; k=0
    for r in reg:
        d=np.load(f"/tmp/body/m/{r['name']}.npz"); V=d['v']; lo,hi=V.min(0),V.max(0)
        if lo[ax]>v or hi[ax]<v or lo[o[0]]>lim[1] or hi[o[0]]<lim[0] or lo[o[1]]>lim[3] or hi[o[1]]<lim[2]: continue
        n=[0,0,0]; n[ax]=1; p=[0,0,0]; p[ax]=v; s=trimesh.intersections.mesh_plane(trimesh.Trimesh(V,d['f'],process=False),n,p)
        if not len(s): continue
        from matplotlib.collections import LineCollection
        a.add_collection(LineCollection(s[:,:,list(o)],colors=[col[k%20]],lw=1.3,label=r['name'])); k+=1
    for w in W:
        p=np.array(w['pts'])
        for i in np.where((p[:-1,ax]-v)*(p[1:,ax]-v)<=0)[0]:
            if lim[0]<p[i,o[0]]<lim[1] and lim[2]<p[i,o[1]]<lim[3]: a.add_patch(plt.Circle((p[i,o[0]],p[i,o[1]]),w['od']/2,fc=(.9,.6,.1,.7),ec='k')); a.text(p[i,o[0]],p[i,o[1]],w['name'][:26],fontsize=6)
    a.set_xlim(*lim[:2]); a.set_ylim(*lim[2:]); a.set_aspect('equal'); a.legend(fontsize=6,loc='upper left'); a.set_title(f'{"xyz"[ax]}={v}'); a.grid(alpha=.3)
plt.tight_layout(); plt.savefig(sys.argv[1],dpi=62)
