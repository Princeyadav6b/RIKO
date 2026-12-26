"""Voxel A* cable router: keeps every cable outside solid parts, hugs structure, packs cables together."""
import numpy as np, numba as nb, trimesh, json
from scipy.ndimage import distance_transform_edt as edt
@nb.njit(cache=True)
def astar(cost,start,goal,hmin):
    nx,ny,nz=cost.shape; N=nx*ny*nz; g=np.full(N,np.inf,np.float32); par=np.full(N,-1,np.int8); D=[(i,j,k) for i in(-1,0,1) for j in(-1,0,1) for k in(-1,0,1) if (i,j,k)!=(0,0,0)]
    hp=[(0.0,0)]; hp.pop(); 
    import_h=0
    s=start[0]*ny*nz+start[1]*nz+start[2]; t=goal[0]*ny*nz+goal[1]*nz+goal[2]; g[s]=0; hp.append((0.0,s)); 
    while hp:
        # pop min
        f,c=hp[0]; last=hp.pop()
        if hp:
            i=0; n=len(hp)
            while True:
                l=2*i+1
                if l>=n: break
                if l+1<n and hp[l+1][0]<hp[l][0]: l+=1
                if hp[l][0]<last[0]: hp[i]=hp[l]; i=l
                else: break
            hp[i]=last
        if c==t: break
        x=c//(ny*nz); y=(c//nz)%ny; z=c%nz; h=np.sqrt(float((x-goal[0])**2+(y-goal[1])**2+(z-goal[2])**2))*hmin
        if f>g[c]+h+1e-3: continue
        for q in range(26):
            dx,dy,dz=D[q]; X,Y,Z=x+dx,y+dy,z+dz
            if X<0 or Y<0 or Z<0 or X>=nx or Y>=ny or Z>=nz: continue
            k=cost[X,Y,Z]
            if k<0: continue
            e=X*ny*nz+Y*nz+Z; w=g[c]+np.sqrt(float(dx*dx+dy*dy+dz*dz))*(k+cost[x,y,z])*.5
            if w<g[e]-1e-4:
                g[e]=w; par[e]=q; H=np.sqrt(float((X-goal[0])**2+(Y-goal[1])**2+(Z-goal[2])**2))*hmin; it=(float(w+H),e); hp.append(it); i=len(hp)-1
                while i>0:
                    p=(i-1)//2
                    if hp[p][0]>hp[i][0]: hp[p],hp[i]=hp[i],hp[p]; i=p
                    else: break
    if not np.isfinite(g[t]): return np.zeros((0,3),np.int64)
    out=[(goal[0],goal[1],goal[2])]; c=t
    while c!=s:
        q=par[c]; dx,dy,dz=D[q]; x=c//(ny*nz)-dx; y=(c//nz)%ny-dy; z=c%nz-dz; out.append((x,y,z)); c=x*ny*nz+y*nz+z
    return np.array(out[::-1])
class Grid:
    def __init__(s,lo,hi,res,parts,region=None):
        s.lo=np.array(lo,float); s.res=res; s.n=np.ceil((np.array(hi)-s.lo)/res).astype(int); occ=np.zeros(s.n,bool)
        for p in parts:
            d=np.load('/tmp/body/m/'+p+'.npz'); v,f=d['v'],d['f']
            if not len(f): continue
            a,b=v.min(0),v.max(0)
            if np.any(b<lo) or np.any(a>hi): continue
            t=v[f]; e=np.linalg.norm(np.stack([t[:,1]-t[:,0],t[:,2]-t[:,1],t[:,0]-t[:,2]],1),axis=2).max(1); n=np.maximum(1,np.ceil(e/(res*.7)).astype(int))
            for k in np.unique(n):
                T=t[n==k]; ij=np.array([(i,j) for i in range(k+1) for j in range(k+1-i)],np.float32)/k
                for c in range(0,len(T),max(1,200000//len(ij))):
                    q=T[c:c+max(1,200000//len(ij))]; P=(q[:,None,0]+(q[:,None,1]-q[:,None,0])*ij[None,:,:1]+(q[:,None,2]-q[:,None,0])*ij[None,:,1:]).reshape(-1,3); I=((P-s.lo)/res).astype(int); I=I[np.all((I>=0)&(I<s.n),1)]; occ[I[:,0],I[:,1],I[:,2]]=1
        s.occ=occ; s.d=(edt(~occ)*res).astype(np.float32); s.region=region; s.wire=np.full(s.n,1e3,np.float32); s.reg=np.ones(s.n,np.float32) if region is None else region(*[s.lo[i]+(np.arange(s.n[i])+.5)*res for i in range(3)])
        print('grid',s.n,'occ %.1f%%'%(occ.mean()*100))
    def ix(s,p): return np.clip(((np.array(p)-s.lo)/s.res).astype(int),0,s.n-1)
    def pt(s,i): return s.lo+(np.asarray(i)+.5)*s.res
    def snap(s,p,free,R=30):
        c=s.ix(p); k=int(R/s.res); a=np.maximum(c-k,0); b=np.minimum(c+k+1,s.n); sub=np.argwhere(free[a[0]:b[0],a[1]:b[1],a[2]:b[2]])+a
        if not len(sub): return None,99
        d=np.linalg.norm(s.pt(sub)-p,axis=1); i=d.argmin(); return sub[i],d[i]
    def route(s,p0,p1,r,via=(),clear=.72,far=2.2,hug=7.):
        """p0/p1 = (point, exit direction or None)"""
        need=r+clear*s.res; free=(s.d>=need)&(s.wire>=r); 
        for shrink in(1,.6,.3):
            c=np.where((s.d>=need*shrink)&(s.wire>=r*shrink),(1+np.clip((s.d-need-hug)/25,0,1)*(far-1))*s.reg,-1).astype(np.float32); near=(s.wire<r+3); c=np.where((c>0)&near,c*.8,c)
            E=[]; 
            for p,d in(p0,p1):
                e=np.array(p,float)+(np.array(d,float)*(r+5) if d is not None else 0); E.append(s.snap(e,c>0))
            V=[s.snap(v,c>0) for v in via]; pts=[E[0]]+V+[E[1]]
            if any(q[0] is None for q in pts): continue
            path=[]; ok=True
            for a,b in zip(pts,pts[1:]):
                q=astar(c,np.array(a[0]),np.array(b[0]),.8)
                if not len(q): ok=False; break
                path+=list(q[1 if path else 0:])
            if ok: break
        else: return None
        P=s.pt(np.array(path)); fix=[np.array(p0[0],float)]; end=[np.array(p1[0],float)]
        P=np.vstack([fix,P,end]); P=s.smooth(P,need*shrink*.92); s.mark(P,r); L=np.linalg.norm(np.diff(P,axis=0),axis=1).sum()
        return P,L,max(E[0][1],E[1][1]),shrink
    def dist(s,P):
        q=(P-s.lo)/s.res-.5; i=np.clip(np.floor(q).astype(int),0,s.n-2); f=np.clip(q-i,0,1); o=0
        for a in(0,1):
            for b in(0,1):
                for c in(0,1): o=o+s.d[i[:,0]+a,i[:,1]+b,i[:,2]+c]*np.where(a,f[:,0],1-f[:,0])*np.where(b,f[:,1],1-f[:,1])*np.where(c,f[:,2],1-f[:,2])
        return o
    def smooth(s,P,need,it=60):
        def rs(P,st):
            l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; k=np.r_[True,np.diff(l)>1e-6]; n=max(4,int(l[-1]/st)); t=np.linspace(0,l[-1],n+1); return np.stack([np.interp(t,l[k],P[k,i]) for i in range(3)],1)
        P=rs(P,s.res*2.2)
        for _ in range(it):
            Q=P.copy(); Q[1:-1]=.5*P[1:-1]+.25*(P[:-2]+P[2:]); ok=s.dist(Q)>=np.minimum(need,s.dist(P)); ok[[0,-1]]=False; P=np.where(ok[:,None],Q,P)
        return P
    def mark(s,P,r):
        for p in np.vstack([P,(P[1:]+P[:-1])/2]):
            c=s.ix(p); k=int(np.ceil((r+8)/s.res)); a=np.maximum(c-k,0); b=np.minimum(c+k+1,s.n); g=np.stack(np.meshgrid(*[s.lo[i]+(np.arange(a[i],b[i])+.5)*s.res for i in range(3)],indexing='ij'),-1); d=np.linalg.norm(g-p,axis=-1)-r; w=s.wire[a[0]:b[0],a[1]:b[1],a[2]:b[2]]; np.minimum(w,d,out=w)
def tube_mesh(P,r,k=8):
    from scipy.interpolate import CubicSpline
    l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; S=CubicSpline(l,P); n=max(6,int(l[-1]/max(3.,r*1.6))); t=np.linspace(0,l[-1],n+1); C=S(t); T=S(t,1); T/=np.linalg.norm(T,axis=1)[:,None]
    u=np.cross(T[0],[1,0,0] if abs(T[0][0])<.8 else [0,1,0]); u/=np.linalg.norm(u); V=[]
    for i in range(len(t)): u=u-T[i]*(u@T[i]); u/=np.linalg.norm(u); w=np.cross(T[i],u); a=np.arange(k)*2*np.pi/k; V.append(C[i]+r*(np.cos(a)[:,None]*u+np.sin(a)[:,None]*w))
    V=np.vstack(V+[C[:1],C[-1:]]); F=[]; m=len(t)
    for i in range(m-1):
        for j in range(k): a,b=i*k+j,i*k+(j+1)%k; F+=[(a,b,b+k),(a,b+k,a+k)]
    e0,e1=m*k,m*k+1; F+=[(e0,(j+1)%k,j) for j in range(k)]+[(e1,(m-1)*k+j,(m-1)*k+(j+1)%k) for j in range(k)]
    return V.astype(np.float32),np.array(F,np.int32),t/l[-1]
