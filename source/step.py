"""STEP AP214 export: one file per module + full assembly. Y-up, +Z front (SolidWorks/Creo front view)."""
import cadquery as cq, json, time, os, sys, numpy as np, gc
from cadquery import Vector as V
from tess import load
OUT='/home/user/humanoid_v3/CAD_STEP/'; os.makedirs(OUT,exist_ok=True)
R=json.load(open('/tmp/body/reg.json')); W=json.load(open('/tmp/body/wires_body.json'))+json.load(open('/tmp/body/wires_head.json'))
rot=lambda s:s.rotate(V(0,0,0),V(1,0,0),-90); g=lambda c:[min(1,max(.02,x)**.4545) for x in c]
def module(r):
    l=r['link']; n=r['name']
    if r.get('head') or l=='jaw' or n.startswith(('head_','v3_head','v3_ear')): return '01_Head'
    if r['group']=='cover': return '09_Outer_Covers'
    if l in('neck_yaw','head') or 'neck' in n: return '02_Neck'
    if l=='torso' or (l.startswith('torso')): return '03_Torso_Battery_Computer'
    if l.startswith('pelvis'): return '04_Pelvis_Waist'
    s='Left' if l.endswith('_L') else 'Right'; arm=l.split('_')[0] in('sh','uarm','farm','wroll','wpitch','hand')
    return {('Left',1):'05_Left_Arm_Hand',('Right',1):'06_Right_Arm_Hand',('Left',0):'07_Left_Leg',('Right',0):'08_Right_Leg'}[(s,int(arm))]
DEV={}
def wire_solid(w):
    s,d=wire_path(w)
    if s is None or d>2.5:                                   # tight cable: build it from joined pieces
        P=w['pts']
        for n in(2,3,4,5,6,8):
            c=[round(i*(len(P)-1)/n) for i in range(n+1)]; q=[wire_path(dict(w,pts=P[a:b+1])) for a,b in zip(c,c[1:])]
            if all(x[0] is not None for x in q) and max(x[1] for x in q)<d-.2: s,d=cq.Compound.makeCompound([x[0] for x in q]),max(x[1] for x in q)
            if d<2.5: break
    DEV[w['name']]=round(float(d),2); return s
def wire_path(w):
    P=np.array(w['pts']); l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; r=w['od']/2
    from scipy.spatial import cKDTree
    k=cKDTree(np.stack([np.interp(np.arange(0,l[-1],.5),l,P[:,i]) for i in range(3)],1)); best=(9e9,None)
    for st in sorted({44,34,28,24,20,18,16,14,12,11,10,max(9,3*r),max(5,2*r)},reverse=True):
        n=max(3,int(l[-1]/st)); t=np.linspace(0,l[-1],n+1); Q=np.stack([np.interp(t,l,P[:,i]) for i in range(3)],1)
        try:
            e=cq.Edge.makeSpline([V(*q) for q in Q]); dv=k.query([p.toTuple() for p in e.positions(np.linspace(0,1,400))])[0].max()   # how far the spline leaves the routed path
            if dv>=best[0]-.2: continue
            pl=cq.Plane(origin=tuple(Q[0]),normal=e.tangentAt(0).toTuple()); s=cq.Workplane(pl).circle(r).sweep(cq.Workplane(obj=cq.Wire.assembleEdges([e])),transition='right').val()
            if s.isValid() and s.Volume()>0 and abs(s.Volume()/(np.pi*r*r*e.Length())-1)<.08: best=(dv,s)
            if best[0]<1.2: break
        except Exception: pass
    return best[1],float(best[0])
if __name__=='__main__':
    t=time.time(); os.makedirs('/tmp/body/w',exist_ok=True); bad=0; mods={}; mode=sys.argv[1]
    for r in R: mods.setdefault(module(r),[]).append(r)
    if mode=='modules':
        for k in sorted(mods):
            a=cq.Assembly(name=k)
            for r in mods[k]: a.add(rot(load(r['name'])),name=r['name'],color=cq.Color(*g(r['color']),r['alpha'] if r['alpha']>.2 else .3))
            a.export(OUT+k+'.step',write_pcurves=False); print(k,len(mods[k]),'parts',round(os.path.getsize(OUT+k+'.step')/1e6,1),'MB',round(time.time()-t),flush=True)
        sys.exit()
    if mode=='full':
        tot=cq.Assembly(name='Humanoid_V3'); f=OUT+'Humanoid_V3_FULL_ASSEMBLY.step'
        for k in sorted(mods):
            a=cq.Assembly(name=k)
            for r in mods[k]: a.add(rot(load(r['name'])),name=r['name'],color=cq.Color(*g(r['color']),r['alpha'] if r['alpha']>.2 else .3))
            tot.add(a,name=k)
        tot.export(f,write_pcurves=False); print('FULL',round(os.path.getsize(f)/1e6,1),'MB',round(time.time()-t)); sys.exit()
    aw=cq.Assembly(name='10_Wiring_Harness'); grp={}
    for w in W:
        s=wire_solid(w)
        if s is None: print('BAD WIRE',w['name']); bad+=1; continue
        s.exportBrep('/tmp/body/w/%d.brep'%w['id']); gn=('Head: ' if w.get('head') else '')+w['group']; grp.setdefault(gn,cq.Assembly(name=gn.replace(' ','_').replace(':','').replace('+','and'))).add(rot(s),name='W%03d_'%w['id']+''.join(c if c.isalnum() else '_' for c in w['name'])[:60],color=cq.Color(*g(w['color'])))
    for gn,a in grp.items(): aw.add(a,name=a.name)
    aw.export(OUT+'10_Wiring_Harness.step',write_pcurves=False); print('off routed path mm, worst:',sorted(DEV.items(),key=lambda x:-x[1])[:12]); print('wires',len(W)-bad,'bad',bad,round(os.path.getsize(OUT+'10_Wiring_Harness.step')/1e6,1),'MB',round(time.time()-t),flush=True)
