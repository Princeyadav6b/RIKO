"""meshes + wires + joints + simulated motion -> parts.json, mesh.b64"""
import json, numpy as np, base64, sys, os, re
sys.path.insert(0,'..'); os.environ.setdefault('MPLCONFIGDIR','/tmp/mpl')
import trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector
from kin import J, LABEL, ankle_ik
from wires_mesh import load
R=json.load(open('/tmp/body/reg.json')); out=[]; blob=bytearray()
src=open('/tmp/web/pack.py').read(); i=src.index('def corner_normals'); exec(src[i:src.index('# ---- baked')])
def ao(RI,p,n,reach,off=.08,NR=20):
    g=(np.arange(NR)+.5)/NR; ph=np.pi*(1+5**.5)*np.arange(NR); H=np.c_[np.sqrt(g)*np.cos(ph),np.sqrt(g)*np.sin(ph),np.sqrt(1-g)]
    n=n/np.maximum(np.linalg.norm(n,axis=1),1e-9)[:,None]; a=np.where(np.abs(n[:,:1])>.8,[[0,1,0]],[[1,0,0]]); t=np.cross(n,a); t/=np.maximum(np.linalg.norm(t,axis=1),1e-9)[:,None]; b=np.cross(n,t); out=np.ones(len(p))
    for s in range(0,len(p),5000):
        P,N_,T,B=p[s:s+5000],n[s:s+5000],t[s:s+5000],b[s:s+5000]; D=(H[None,:,0,None]*T[:,None]+H[None,:,1,None]*B[:,None]+H[None,:,2,None]*N_[:,None]); O=np.repeat(P+N_*off,NR,axis=0); D=D.reshape(-1,3)
        loc,ri,_=RI.intersects_location(O,D,multiple_hits=False); w=np.zeros(len(O)); w[ri]=np.clip(1-np.linalg.norm(loc-O[ri],axis=1)/reach,0,1)**.6; out[s:s+5000]=1-w.reshape(-1,NR).mean(1)
    return out
SK=('visor_window',); nm=lambda r:re.sub('^(head_|v3_head_)','',r['name'])
ARM=re.compile('^(uarm|farm|wroll|wpitch|hand)')
def occ(sel):
    V=[];F=[];o0=0
    for r in R:
        if nm(r).startswith(SK) or not sel(r): continue
        d=np.load(f"/tmp/body/m/{r['name']}.npz"); V.append(d['v']); F.append(d['f']+o0); o0+=len(d['v'])
    return RayMeshIntersector(trimesh.Trimesh(np.concatenate(V),np.concatenate(F),process=False),scale_to_box=False)
# the arms move, so they must not leave a baked shadow on the thighs (and the other way round)
RI_={0:occ(lambda r:not ARM.match(r['link'])),1:occ(lambda r:bool(ARM.match(r['link'])))}
def despeck(a,f,p):
    """lone dark points on seams of the big smooth covers: lift them to the mean of their neighbours"""
    from scipy.sparse import coo_matrix
    _,w=np.unique(np.round(p,2),axis=0,return_inverse=True); w=w.ravel(); n=w.max()+1; top=np.zeros(n); np.maximum.at(top,w,a); e=w[np.r_[f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]]; e=np.r_[e,e[:,::-1]]
    G=coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),shape=(n,n)).tocsr(); G.data[:]=1
    for _ in range(3): top=np.maximum(top,(G@top)/np.maximum(np.asarray(G.sum(1)).ravel(),1))
    return np.maximum(a,top[w]-.12)
def glass(P,N):
    """visor normals from the real smooth surface (head3.py), so reflections are not broken by the triangles"""
    from scipy.spatial import cKDTree
    z=np.load('/tmp/body/w/visor_nrm.npz'); w,i=cKDTree(z['p']).query(P,k=4); w=1/(w+.02); n=(z['n'][i]*w[...,None]).sum(1); n/=np.linalg.norm(n,axis=1)[:,None]; d=(n*N).sum(1); return np.where((d>.8)[:,None],n,np.where((d<-.8)[:,None],-n,N))
def put(a):
    while len(blob)%4: blob.append(0)
    o=len(blob); blob.extend(a.tobytes()); return o
for r in R:
    d=np.load(f"/tmp/body/m/{r['name']}.npz"); hd=r['name'].startswith(('head_','v3_head_'))
    if not len(d['f']): continue
    P,N=corner_normals(d['v'].astype(float),d['f']);
    if r['name'].startswith('v3_head_visor'): N=glass(P,N)
    c=(P.max(0)+P.min(0))/2; ext=(P.max(0)-P.min(0)).max()/2; sc=min(100.,32000/max(ext,1))
    p=np.round((P-c)*sc).astype('<i2'); n=np.clip(np.round(N*127),-127,127).astype('i1'); q=np.c_[p.astype('i4'),n.astype('i4')]; uq,idx=np.unique(q,axis=0,return_inverse=True); idx=idx.ravel(); big=len(uq)>65535
    lit=nm(r).startswith(SK) or 'light' in r['name']; cov=r['group']=='cover'
    if lit: A=np.full(len(uq),255,'u1')
    else:
        a_=ao(RI_[int(bool(ARM.match(r['link'])))],uq[:,:3]/sc+c,uq[:,3:]/127.,9. if hd else 26.,.4 if cov else .08)
        if cov: a_=despeck(a_,idx.reshape(-1,3),uq[:,:3]/sc)
        A=np.clip(np.round(255*np.clip(a_,.06,1)**1.15),0,255).astype('u1')
    g=r['group']; out.append(dict(n=r['name'],g=g,l=r['link'],c=[round(x,4) for x in r['color']],a=r['alpha'],r=r['rough'],m=r['metal'],w=round(r['mass'],1),t=[round(float(x),3) for x in c],s=round(sc,4),nv=len(uq),ni=len(idx),b=int(big),o=[put(uq[:,:3].astype('<i2')),put(uq[:,3:].astype('i1')),put(idx.astype('<u4' if big else '<u2')),put(A)]))
# ---- wires ----
FX={f['id']:f for f in json.load(open('/tmp/body/wflex.json'))}; WR=[]
for w in load():
    f=FX[w['id']]; P=np.array(w['pts']); n=len(P); l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]; k=[0]                # keep points where direction changes or every 14 mm
    for i in range(1,n-1):
        a=P[i]-P[k[-1]]; b=P[i+1]-P[i]; 
        if l[i]-l[k[-1]]>14 or a@b<.985*np.linalg.norm(a)*np.linalg.norm(b): k.append(i)
    k.append(n-1); WR.append(dict(id=w['id'],n=w['name'],s=w['sig'],sp=w['spec'],d=w['od'],c=w['color'],g=w['group'],L=w['L'],x=f['slack'],a=f['anc'],h=int(w['id']>=1000),p=np.round(P[k],1).ravel().tolist(),W={j:np.round(np.array(v)[k],2).tolist() for j,v in f['W'].items()}))
# ---- simulated motion ----
import mujoco; m=mujoco.MjModel.from_xml_path('/tmp/body/humanoid_v3_mujoco.xml'); QA={n:m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in J}; MO={}
def crank(q):                                             # ankle linkage: crank angle + rod transform tables are solved in JS from the same geometry
    return q
for k,fn,dt,v in(('walk','tr_walk_500.npz',.01,.5),('squat','tr_squat.npz',.02,0.)):
    Q=np.load('/tmp/body/'+fn)['Q']; st=2; Q=Q[::st]; js=[j for j in J if np.abs(Q[:,QA[j]]).max()>1e-4]; MO[k]=dict(dt=dt*st,v=v,root=np.round(np.c_[Q[:,0]*1000,Q[:,1]*1000+np.arange(len(Q))*dt*st*v*1000,Q[:,2]*1000],1).tolist(),j={j:np.round(np.degrees(Q[:,QA[j]]),2).tolist() for j in js})
print({k:(len(v['root']),v['root'][0],v['root'][-1]) for k,v in MO.items()})
json.dump(dict(parts=out,wires=WR,J={n:[v[0],list(v[1]),list(v[2]),v[3],v[4]] for n,v in J.items()},LAB=LABEL,motion=MO),open('parts.json','w'),separators=(',',':')); open('mesh.b64','w').write(base64.b64encode(bytes(blob)).decode()); print(len(out),'parts',len(WR),'wires',len(blob)/1e6,'MB mesh',os.path.getsize('parts.json')/1e6,'MB json')
