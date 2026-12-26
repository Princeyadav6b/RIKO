"""New face: one-piece soft skin over the old mask / jaw / lips (these stay as moving carriers), smoked visor with an air gap, round ear pods, slim brows. Head frame -> body frame."""
from skinlib import *
from tess import load
import sys; sys.path.insert(0,'/tmp/head'); _c=os.getcwd(); os.chdir('/tmp/head')
from shell import outer_inner, closed_solid, C as CT
from surf import dirs
from scipy.ndimage import maximum_filter, minimum_filter
from scipy.interpolate import griddata
Po,Pin,th,ph,f0,ri=outer_inner(); outer=cq.Shape.importBrep('outer.brep'); os.chdir(_c)
def true_radius(D,f):
    """radius of the real old outer parts along every grid ray (max over a small bundle, so nothing pokes through between grid nodes)"""
    import trimesh; from trimesh.ray.ray_pyembree import RayMeshIntersector as RI
    Vs,Fs,k=[],[],0
    for nm in('mask','jaw','lip_upper','lip_lower','crown','nape','hub_L','hub_R'): d=np.load('/tmp/head/m/'+nm+'.npz'); Vs.append(d['v']); Fs.append(d['f']+k); k+=len(d['v'])
    m=trimesh.Trimesh(np.vstack(Vs).astype(float),np.vstack(Fs),process=False); ri_=RI(m); a=np.gradient(D,axis=0); b=np.gradient(D,axis=1); best=f.copy()
    for p in(-.5,0,.5):
        for q in(-.5,0,.5):
            d=D+p*a+q*b; d/=np.linalg.norm(d,axis=-1,keepdims=True); d=d.reshape(-1,3); loc,ir,_=ri_.intersects_location(CT+d*300,-d,multiple_hits=False); r=np.zeros(len(d)); r[ir]=np.linalg.norm(loc-CT,axis=1); r=r.reshape(f.shape); best=np.where(r>best,r,best)
    return best
TH,PH=np.meshgrid(th,ph,indexing='ij'); D=dirs(TH,PH); f=np.linalg.norm(Po-CT,axis=-1); D=(Po-CT)/f[...,None]
SKINC=(.80,.735,.69); LIPC=(.66,.40,.355); BROW=(.055,.042,.036); L=cq.Location(V(0,0,HEAD0)); EYE=(32.6,-73.7,.4)
def per(a,fn,k=14): b=np.r_[a[-k-1:-1],a,a[1:k+1]]; return fn(b)[k:-k]
G=lambda a,s: per(a,lambda b:gaussian_filter1d(gaussian_filter1d(b,s,axis=0,mode='nearest'),s,axis=1,mode='nearest'))
x,y,z=Po[...,0],Po[...,1],Po[...,2]; ax_=np.abs(x); front=y<-40
def bump(cx,cz,rx,rz,p=2.): return np.exp(-(np.abs((ax_-cx)/rx)**p+np.abs((z-cz)/rz)**p))*front
n=normals(Po); cs=np.clip((n*D).sum(-1),.55,1); f1=true_radius(D,f); print('old surface above grid, max',round(float((f1-f)[front].max()),2)); dd_=f1-f; dd_=np.where((dd_>2.6)|~front,0,np.clip(dd_,0,2.6)); dd_=G(per(dd_,lambda q:maximum_filter(q,(3,3),mode='nearest')),.6); f=f+dd_
# ---- base envelope: 1.4 mm over everything, crease of the old mouth and the big lips smoothed away ----
b=f+1.45/cs; m=np.clip(1.6*np.exp(-((ax_/37)**4+((z+76)/19)**4)),0,1)*front; clo=per(b,lambda q:minimum_filter(maximum_filter(q,(11,9),mode='nearest'),(11,9),mode='nearest')); clo=G(clo,1.6)
lo=G(per(b,lambda q:gaussian_filter1d(gaussian_filter1d(q,3.2,axis=0,mode='nearest'),3.2,axis=1,mode='nearest')),1.); env=np.maximum(f+1.2/cs,.55*clo+.45*lo+.35); env=np.maximum(G(env,1.0),f+1.05/cs)
r=(1-m)*b+m*env
# softer cheeks, fuller brow ridge
r=r+1.5*bump(47,-20,19,17)+1.1*bump(30,27,24,7)+.8*bump(0,-104,17,9)+1.7*bump(0,-10,6.5,24,2.4)
r=G(r,.55); r=np.maximum(r,f+1.05/cs)
# ---- new, smaller lips ----
LW=22.5
zc=lambda a:-77.2+3.5*(a/LW)**2-.5*np.exp(-(a/5.)**2)
hu=lambda a:np.maximum(.25,8.0*np.sqrt(np.clip(1-(a/LW)**2,0,1))**1.05-1.5*np.exp(-(a/3.6)**2)+.5*np.exp(-((a-6.)/3.5)**2)); hl=lambda a:np.maximum(.25,9.6*np.clip(1-(a/LW)**2,0,1)**.72)
u=(z-zc(ax_)); mth=(ax_<LW+4)&front; up=np.clip(u/hu(ax_),0,1); dn=np.clip(-u/hl(ax_),0,1); taper=np.clip(1-(ax_/(LW+1))**4,0,1)
lip=np.where(u>=0,np.sin(np.pi*np.clip(up,0,1)**.72)*1.75,np.sin(np.pi*np.clip(dn,0,1)**.62)*2.15)*taper*mth
r=r+G(lip,.45)-1.15*np.exp(-(u/1.7)**2)*np.clip(1-(ax_/(LW+4))**6,0,1)*front; r=np.maximum(r,f+.75/cs)
PN=CT+D*r[...,None]; PN[-1]=PN[0]
def cap(P):                                                           # flat end rings for the closed solid
    P=P.copy(); 
    for j,s in((0,1),(-1,-1)): P[:,j,0]=P[:,j,0].mean()
    P[-1]=P[0]; return P
# ---- visor: stands off the forehead, air passes behind it ----
fr=G(per(f+1/cs,lambda q:gaussian_filter1d(gaussian_filter1d(q,4.,axis=0,mode='nearest'),4.,axis=1,mode='nearest')),1.2); off=1.9+3.2*np.exp(-(ax_/60)**4)*np.clip((-y-15)/45,0,1); rv=np.maximum(fr+off,f+off*.9+.4); rv=np.maximum(G(rv,1.6),f+2.1)
PV=cap(CT+D*rv[...,None]); PVi=cap(CT+D*(rv-1.7)[...,None]); PN=cap(PN); print('visor gap min',round(float((rv-1.7-f)[front&(z>30)&(z<95)].min()),2),'skin min',round(float((r-f)[front].min()),2))
SN=closed_solid(PN); SV=closed_solid(PV); SVi=closed_solid(PVi)
yz=lambda P,L_=300:W('YZ',origin=(-L_/2,0,0)).polyline(P).close().extrude(L_)
def smooth(P,n=12):
    q=np.array(P,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]; return [tuple(map(float,v)) for v in PchipInterpolator(s,q)(np.linspace(0,s[-1],n*len(P)//2))]
VL=[(-140,36.6),(-104,36.6),(-84,35.4),(-64,31),(-46,22),(-34,9),(-24,-7),(-12,-17)]        # lower visor edge, front -> ear
VU=[(-140,87.5),(-98,87.5),(-80,84.5),(-60,74),(-40,57),(-22,38),(-6,20),(7,5),(16,-8)]
vis=W(obj=SV).cut(W(obj=SVi)).intersect(yz(smooth(VL)+smooth(VU)[::-1]))
VZ=53.5; win=lambda k:W('XZ',origin=(0,-50,0)).center(0,VZ).rect(90+k,25+k).extrude(90).edges('|Y').fillet(11.5)
th_=lambda r_:cyl(r_,(0,-150,79.5),(0,1,0),100)
vis=big(vis); vw=big(vis.intersect(win(0))); vis=big(vis.cut(win(.5)).cut(th_(5.6))); tw=big(W(obj=SV).cut(W(obj=SVi)).intersect(th_(5.4)))
# ---- skin ----
SB=[(-140,33.6),(-104,33.6),(-85,32.4),(-66,28),(-48,19),(-37.5,6),(-31.5,-9),(-30.5,-24),(-33,-44),(-37,-66),(-43,-88),(-50,-108),(-56,-135)]
sk=W(obj=SN).cut(W(obj=outer)).intersect(yz(smooth(SB)+[(-140,-135)]))
def almond(s,k=0.):
    U=[(-15.6,-1.6),(-12.6,3.6),(-7,7.6),(0,9.0),(7,8.1),(12.4,5.0),(16.6,1.1)]; Lw=[(16.6,1.1),(12.4,-3.6),(6.4,-6.6),(0,-7.4),(-7,-6.6),(-12.2,-4.6),(-15.6,-1.6)]        # slightly raised outer corner
    q=lambda P:[(s*(EYE[0]+a*(1+k/16)),EYE[2]+b*(1+k/9)) for a,b in P]; A_,B_=q(U),q(Lw); return W('XZ',origin=(0,-45,0)).moveTo(*A_[0]).spline(A_[1:],includeCurrent=True).spline(B_[1:],includeCurrent=True).close().extrude(80)
for s in(1,-1):
    sk=sk.cut(almond(s)).cut(W(obj=cq.Solid.makeSphere(17.95,V(0,0,0),V(0,0,1),-90,90,360).translate(V(s*EYE[0],EYE[1],EYE[2])))).cut(W(obj=cq.Solid.makeCylinder(2.3,18,V(s*8.2,-111.5,-52.5),V(0,.35,1)))).cut(cyl(1.55,(s*31,-130,28),(0,1,0),60))
X_=np.linspace(-LW+.6,LW-.6,25); sk=sk.cut(ribbon([(a,float(zc(abs(a)))) for a in X_],.55,'XZ',60,80))
sk=big(sk)
Xl=np.linspace(-LW,LW,41); up_=[(float(a),float(zc(abs(a))+hu(abs(a))*.97)) for a in Xl]; dn_=[(float(a),float(zc(abs(a))-hl(abs(a))*.97)) for a in Xl[::-1]]; lipT=W('XZ',origin=(0,-80,0)).polyline(up_+dn_).close().extrude(60)
lips=sk.intersect(lipT); skin=big(sk.cut(lipT)); print('skin',round(val(skin).Volume()/1000,1),'lips',[round(q.Volume()/1000,2) for q in pieces(lips)],val(skin).isValid())
put=lambda s:val(s).moved(L)
reg=json.load(open('/tmp/body/reg.json')); by={r['name']:r for r in reg}
for nm in list(by):
    if nm in('head_ear_L','head_ear_R','head_brow_L','head_brow_R','neck_boot_TPU'): del by[nm]
json.dump(list(by.values()),open('/tmp/body/reg.json','w'),indent=0)
H=lambda n_,s,c,g='skin',**k:add('v2_face_'+n_,put(s),'head',g,c,**k)
H('skin',skin,SKINC,rho=1.07,rough=.5); H('lips',lips,LIPC,rho=1.07,rough=.42)
H('visor',vis,GLOSS,rho=1.2,rough=.09); H('visor_window',vw,(.006,.007,.012),rho=1.2,rough=.04,alpha=.82); H('visor_ir_window',tw,(.03,.03,.034),rho=.95,rough=.3)
# ---- brows: thin tapered bars riding on the skin ----
for s,t in((1,'L'),(-1,'R')):
    c_=[(15.5,22.6),(23,26.6),(33,28.9),(43,28.2),(53,23.2)]; wd=[1.3,1.75,1.65,1.25,.55]; q=np.array(c_); T_=np.gradient(q,axis=0); nn=np.c_[-T_[:,1],T_[:,0]]; nn/=np.linalg.norm(nn,axis=1)[:,None]; A_=q+nn*np.array(wd)[:,None]; B_=(q-nn*np.array(wd)[:,None])[::-1]; F_=lambda P:[(s*a,b) for a,b in P]
    pr=W('XZ',origin=(0,-50,0)).moveTo(*F_(A_)[0]).spline(F_(A_)[1:],includeCurrent=True).lineTo(*F_(B_)[0]).spline(F_(B_)[1:],includeCurrent=True).close().extrude(80)
    PB=cap(CT+D*(r+1.15)[...,None]); PBi=cap(CT+D*(r+.12)[...,None]); br=big(W(obj=closed_solid(PB)).cut(W(obj=closed_solid(PBi))).intersect(pr)); H('brow_'+t,br,BROW,rho=1.1,rough=.75)
# ---- ear pods ----
for s,t in((1,'L'),(-1,'R')):
    o=(s*75.5,4,-20); dd=(s,0,0); R0=18.5; pod=disc_cap(o,dd,29.5,8.2,t=2.,crown=1.6).union(rev([(29.5,.2),(29.5,-18),(27.5,-18),(27.5,.2)],o,dd)).cut(W(obj=SV)).cut(rev([(R0-1.9,8.6),(R0+1.9,8.6),(R0+1.9,16),(R0-1.9,16)],o,dd)).cut(cyl(2.4,(s*60,0,-23.4),dd,60))
    pod=big(pod); H('ear_pod_'+t,pod,GRAPH,rho=1.15,rough=.42); H('ear_ring_'+t,rev([(R0-1.7,8.7),(R0+1.7,8.7),(R0+1.7,10.1),(R0+1.1,10.6),(R0-1.1,10.6),(R0-1.7,10.1)],o,dd),COPPER,**dict(CM,rho=1.2))
save()
# ---- changes to old parts: colours, thermal eye behind the visor, air holes for the depth camera, eyelids more open ----
reg=json.load(open('/tmp/body/reg.json')); by={r['name']:r for r in reg}
def setp(nm,s=None,**k):
    r_=by[nm]; r_.update(k)
    if s is not None: s=val(s); s.exportBrep(Q+nm+'.brep'); v0=r_['vol']; r_['vol']=s.Volume()/1000; r_['mass']*=r_['vol']/v0
for nm,c in(('head_crown',PEARL),('head_mask',PEARL),('head_nape',GRAPH),('head_jaw',GRAPH),('head_hub_L',GRAPH),('head_hub_R',GRAPH),('head_lip_upper',GRAPH),('head_lip_lower',GRAPH)): setp(nm,color=c,rough=.4 if c==PEARL else .55)
import sys as _s
flag='/tmp/body/face2_done'
if not os.path.exists(flag):
    Z0=HEAD0; mk=W(obj=load('head_mask')).cut(cyl(5.2,(0,-150,Z0+79.5),(0,1,0),100))
    for a in(-39,-26,26,39): mk=mk.cut(slot((a,-85,Z0+73.6),9.5,4.6,60))
    setp('head_mask',big(mk)); setp('head_touch_forehead',W(obj=load('head_touch_forehead')).cut(cyl(6.4,(0,-150,Z0+79.5),(0,1,0),100)))
    q=load('head_thermal_MLX90640'); yo=float(np.interp(79.5,[70,100],[0,0])); bbm=W(obj=load('head_mask')).intersect(bx(6,9,-120,-60,Z0+78,Z0+81)).val().BoundingBox(); ys=float(bbm.ymin); bb=q.BoundingBox(); setp('head_thermal_MLX90640',q.translate(V(0,ys+1.2-bb.ymin-3,51.5))); print('thermal eye y',round(ys,1))
    for s,t in((1,'L'),(-1,'R')):
        E=V(s*EYE[0],EYE[1],EYE[2]+Z0)
        for nm,a in((f'head_eyelid_upper_{t}',-9.),(f'head_lid_edge_upper_{t}',-9.),(f'head_eyelid_lower_{t}',4.5),(f'head_lid_edge_lower_{t}',4.5)): setp(nm,load(nm).rotate(E,E+V(1,0,0),a))
    open(flag,'w').write('1')
json.dump(list(by.values()),open('/tmp/body/reg.json','w'),indent=0)
