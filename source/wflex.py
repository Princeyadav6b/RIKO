"""Wires bend with the joints: every wire point gets a weight 0..1 for each joint between its two end links.
Gives (1) extra cable length each joint needs, (2) weights for the viewer, (3) wire-vs-part check in moving poses. -> /tmp/body/wflex.json"""
import json, numpy as np, sys
from wires_mesh import load; from kin import J, rot, fk
def up(l):
    o=[l]
    while o[-1] in J: o.append(J[o[-1]][0])
    return o
def smooth(x): x=np.clip(x,0,1); return x*x*(3-2*x)
def weights(w,Z=75.):
    P=np.array(w['pts']); l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; A,B=up(w['la']),up(w['lb']); anc=next(x for x in A if x in B); asc=A[:A.index(anc)]; dsc=B[:B.index(anc)][::-1]; seq=asc+dsc; W={}
    if not seq: return anc,{}
    g=[]                                                   # joints that share a centre bend together
    for j in seq:
        o=np.array(J[j][1],float)
        if g and np.linalg.norm(g[-1][0]-o)<1 and (g[-1][1][0] in asc)==(j in asc): g[-1][1].append(j)
        else: g.append([o,[j]])
    c=[]; lo=0
    for o,js in g:
        dd=np.linalg.norm(P-o,axis=1).copy(); dd[l<lo]=1e9; i=int(dd.argmin()); c.append(l[i]); lo=l[i]
    L=l[-1]; n=len(g); m=min(14.,L/(n*6)); c=np.array(c)   # 14 mm at each end stays rigid with its connector
    for i in range(n): c[i]=np.clip(c[i],m+(L-2*m)*(i+.5)/(n*2),L-m-(L-2*m)*(n-i-.5)/(n*2))
    for i,(o,js) in enumerate(g):
        a=max(m,c[i]-Z,(c[i-1]+c[i])/2 if i else m); b=min(L-m,c[i]+Z,(c[i]+c[i+1])/2 if i<n-1 else L-m); s=smooth((l-a)/max(b-a,1e-6))
        for j in js: W[j]=(1-s) if j in asc else s
    return anc,W
def bend(w,q,T=None):
    """wire centre line in pose q (body frame)"""
    T=T or fk(q); anc,W=w['_w'] if '_w' in w else weights(w); P=np.c_[np.array(w['pts']),np.ones(len(w['pts']))]
    order=sorted(W,key=lambda j:len(up(j))); o=P.copy()
    for j in reversed(order):
        a=q.get(j,0.)
        if a: 
            p,org,ax,_,_=J[j]; org=np.array(org,float); k=np.array(ax,float); v=o[:,:3]-org; t=np.radians(a)*W[j]; o[:,:3]=org+v*np.cos(t)[:,None]+np.cross(k,v)*np.sin(t)[:,None]+k*(v@k)[:,None]*(1-np.cos(t))[:,None]
    return (T[anc]@o.T).T[:,:3]
ln=lambda P:np.linalg.norm(np.diff(P,axis=0),axis=1).sum()
if __name__=='__main__':
    WS=load(); out=[]; grp={}
    for w in WS:
        w['_w']=weights(w); ks=[j for j in w['_w'][1]]; L0=ln(np.array(w['pts'])); ex=0; worst=None
        T0=fk({}); rng=np.random.default_rng(1); cand=[{}]
        for j in ks: cand+=[{j:J[j][3]*f} for f in(.5,1)]+[{j:J[j][4]*f} for f in(.5,1)]
        for _ in range(60 if ks else 0): cand.append({j:rng.choice([J[j][3],0,J[j][4]]) for j in ks})
        for q in cand:
            d=ln(bend(w,q,T0))-L0
            if d>ex: ex=d; worst=q
        w['slack']=ex; grp.setdefault(w['group'],[]).append(ex); out.append(dict(id=w['id'],anc=w['_w'][0],W={j:np.round(v,3).tolist() for j,v in w['_w'][1].items()},slack=round(ex,1),worst=worst and {k:float(v) for k,v in worst.items() if v}))
    json.dump(out,open('/tmp/body/wflex.json','w'))
    for g,v in grp.items(): print('%-14s max extra %.0f mm, total %.2f m'%(g,max(v),sum(v)/1000))
    for w in sorted(WS,key=lambda w:-w['slack'])[:14]: print('  %-52s L %.0f + %.0f'%(w['name'],w['L'],w['slack']))
    if len(sys.argv)>1:
        import trimesh; R=[r for r in json.load(open('/tmp/body/reg.json')) if not r['name'].startswith(('plug_','head_'))]; MM=[]
        for r in R: d=np.load('/tmp/body/m/'+r['name']+'.npz'); MM.append((r['name'],r['link'],trimesh.Trimesh(d['v'],d['f'],process=False)))
        POSE=dict(squat=dict(thigh_L=-80,shin_L=100,ankle_L=-25,thigh_R=-80,shin_R=100,ankle_R=-25),step=dict(thigh_L=-45,shin_L=50,thigh_R=15,shin_R=20,ankle_R=-20),reach=dict(sh_pitch_L=-85,sh_roll_L=-10,farm_L=-20,sh_pitch_R=-60,sh_roll_R=20,farm_R=-90),turn=dict(torso=45,neck_yaw=50,head=15,hip_yaw_L=25,hip_roll_L=-25,wroll_L=60))
        for pn,q in POSE.items():
            T=fk(q); bad={}
            for w in WS:
                if w['group'].startswith(('Face','Head s','Head p','Head d')) or not any(j in q for j in w['_w'][1]): continue
                C=bend(w,q,T); l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]; r=w['od']/2; C=C[(l>r+12)&(l<l[-1]-r-12)]
                if not len(C): continue
                for n,lk,m in MM:
                    p=trimesh.transform_points(C,np.linalg.inv(T[lk])); b=m.bounds; p=p[np.all((p>b[0]-r)&(p<b[1]+r),1)]
                    if len(p):
                        d=-trimesh.proximity.signed_distance(m,p) if m.is_watertight else trimesh.proximity.closest_point(m,p)[1]; e=(d-r).min()
                        if e<-1.: bad.setdefault(w['name'],[]).append((round(float(e),1),n))
            print('POSE',pn,len(bad),'wires touch >1 mm'); [print('   ',k,sorted(v)[:3]) for k,v in list(bad.items())[:40]]
