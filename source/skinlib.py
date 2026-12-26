"""Smooth shells for the V2 body: cross-section keys -> C2 B-spline surface -> closed solid -> thin panels."""
from lib import *
from scipy.interpolate import PchipInterpolator, make_interp_spline
from scipy.ndimage import gaussian_filter1d
from OCP.Geom import Geom_BSplineSurface
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array1OfReal, TColStd_Array1OfInteger
from OCP.gp import gp_Pnt
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_MakeWire
from OCP.BRepLib import BRepLib
from OCP.TopoDS import TopoDS
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SHELL
PEARL=(.80,.795,.775); GRAPH=(.050,.055,.063); GLOSS=(.010,.011,.014); COPPER=(.70,.27,.10); SOFT=(.022,.024,.027)
PM=dict(rho=1.15,rough=.36); GM=dict(rho=1.15,rough=.52); CM=dict(rho=2.7,metal=1.,rough=.32)
def grid(keys,nu=72,nv=36,smooth=1.2,axis='z'):
    """keys: rows (t, cx, cy, half width, front depth, back depth, front exponent, back exponent). axis z: section in XY; axis y: section in XZ (front=down, back=up)"""
    K=np.array(keys,float); t=np.linspace(K[0,0],K[-1,0],nv); C=np.c_[[PchipInterpolator(K[:,0],K[:,i])(t) for i in range(1,8)]].T
    if smooth:
        e=8; pad=np.r_[2*C[:1]-C[1:e+1][::-1],C,2*C[-1:]-C[-e-1:-1][::-1]]; S=gaussian_filter1d(pad,smooth,axis=0)[e:-e]; w=np.minimum(np.arange(nv),np.arange(nv)[::-1])[:,None]/3.; w=np.clip(w,0,1); C=S*w+C*(1-w)
    a=np.linspace(0,2*np.pi,nu+1)+np.pi/2; c,s=np.cos(a),np.sin(a); P=np.zeros((nu+1,nv,3))
    for j,(cx,cy,hw,f,b,nf,nb) in enumerate(C):
        n=np.where(s>0,nb,nf); g=lambda q:np.sign(q)*np.abs(q)**(2/n); u,v=cx+hw*g(c),cy+np.where(s>0,b,f)*g(s)
        P[:,j]=np.c_[u,v,np.full(nu+1,t[j])] if axis=='z' else np.c_[u,np.full(nu+1,t[j]),v]
    # even arc-length spacing round the section keeps the surface fair at the superellipse corners
    for j in range(nv):
        q=P[:,j]; l=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]; x=np.linspace(0,l[-1],nu+1); P[:,j]=np.c_[[np.interp(x,l,q[:,k]) for k in range(3)]].T
    P[-1]=P[0]; return P
def normals(P):
    du=np.gradient(np.r_[P[-3:-1],P,P[1:3]],axis=0)[2:-2]; dv=np.gradient(P,axis=1); n=np.cross(du,dv); n/=np.linalg.norm(n,axis=2,keepdims=True); c=P[:-1].mean(0); 
    if ((P-c[None])*n).sum(-1).mean()<0: n=-n
    return n
def offset(P,t,ext=6.):
    """inner skin, extended past both ends so a cut opens the tube"""
    Q=P-normals(P)*t; ax=int(np.argmax(np.abs(P[:,-1].mean(0)-P[:,0].mean(0)))); s=np.sign(P[0,-1,ax]-P[0,0,ax]); Q[:,:,ax]=P[:,:,ax]
    if ext: a=Q[:,:1].copy(); b=Q[:,-1:].copy(); a[...,ax]-=s*ext; b[...,ax]+=s*ext; Q=np.concatenate([a,Q,b],1)
    return Q
def solid(P):
    nu,nv,_=P.shape; su=make_interp_spline(np.arange(nu),P,k=3,axis=0,bc_type='periodic'); sv=make_interp_spline(np.arange(nv),np.moveaxis(su.c,1,0),k=3,axis=0); c=np.moveaxis(sv.c,0,1)
    km=lambda t:np.unique(np.round(t,9),return_counts=True)
    A=TColgp_Array2OfPnt(1,c.shape[0],1,c.shape[1])
    # clamp the periodic direction by knot insertion: re-interpolate with clamped ends using periodic end slopes
    d=su.derivative()(0.); s2=make_interp_spline(np.arange(nu),P,k=3,axis=0,bc_type=([(1,d)],[(1,d)])); sv=make_interp_spline(np.arange(nv),np.moveaxis(s2.c,1,0),k=3,axis=0); c=np.moveaxis(sv.c,0,1); (ku,mu),(kv,mv)=km(s2.t),km(sv.t)
    A=TColgp_Array2OfPnt(1,c.shape[0],1,c.shape[1]); [A.SetValue(i+1,j+1,gp_Pnt(*map(float,c[i,j]))) for i in range(c.shape[0]) for j in range(c.shape[1])]
    def R(k):
        a=TColStd_Array1OfReal(1,len(k)); [a.SetValue(i+1,float(x)) for i,x in enumerate(k)]; return a
    def I(k):
        a=TColStd_Array1OfInteger(1,len(k)); [a.SetValue(i+1,int(x)) for i,x in enumerate(k)]; return a
    f=BRepBuilderAPI_MakeFace(Geom_BSplineSurface(A,R(ku),R(kv),I(mu),I(mv),3,3,False,False),1e-6).Face(); sew=BRepBuilderAPI_Sewing(2e-3); sew.Add(f); ax=int(np.argmax(np.abs(P[:,-1].mean(0)-P[:,0].mean(0))))
    ex=TopExp_Explorer(f,TopAbs_EDGE)
    while ex.More():
        e=TopoDS.Edge_s(ex.Current()); ex.Next(); b=cq.Edge(e).BoundingBox(); sp=[b.xmax-b.xmin,b.ymax-b.ymin,b.zmax-b.zmin][ax]
        if sp<1e-3: sew.Add(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(e).Wire(),True).Face())
    sew.Perform(); sh=TopoDS.Shell_s(TopExp_Explorer(sew.SewedShape(),TopAbs_SHELL).Current()); so=BRepBuilderAPI_MakeSolid(sh).Solid(); BRepLib.OrientClosedSolid_s(so); s=cq.Solid(so); assert s.isValid() and s.Volume()>0; return s
def tube_shell(keys,t=2.4,**k): P=grid(keys,**k); return W(obj=solid(P)),W(obj=solid(offset(P,t)))
def ribbon(pts,g,plane,L,start,n=None):
    """thin seam cutter through pts (local 2D), width g, extruded L from start along the plane normal"""
    p=np.array(pts,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; cs=PchipInterpolator(s,p); u=np.linspace(0,s[-1],n or max(9,len(p)*3)); q=cs(u); t=np.gradient(q,axis=0); m=np.c_[-t[:,1],t[:,0]]; m/=np.linalg.norm(m,axis=1)[:,None]; a=q+m*g/2; b=(q-m*g/2)[::-1]
    return W(plane).workplane(offset=start).moveTo(*a[0]).spline([tuple(x) for x in a[1:]],includeCurrent=True).lineTo(*b[0]).spline([tuple(x) for x in b[1:]],includeCurrent=True).close().extrude(L)
def region(pts,plane,L,start,smooth=True):
    """filled region under a spline (closed by straight lines through the last points)"""
    return W(plane).workplane(offset=start).polyline([tuple(p) for p in pts]).close().extrude(L)
def rev(profile,o,d):
    """revolve (r, h) profile about axis d through o; h measured along d"""
    d=np.array(d,float); x=(0,0,1) if abs(d[2])<.9 else (1,0,0); s=W('XZ').polyline([(r,h) for r,h in profile]).close().revolve(360,(0,0,0),(0,1,0)); pl=cq.Plane(origin=tuple(o),normal=tuple(d),xDir=x); return W(obj=val(s).moved(cq.Location(pl)))
def arcprof(r0,r1,h0,h1,bul,n=9):
    """bulged generator line from (r0,h0) to (r1,h1)"""
    u=np.linspace(0,1,n); return [(r0+(r1-r0)*x+bul*4*x*(1-x),h0+(h1-h0)*x) for x in u]
def disc_cap(o,d,r,h,t=2.,crown=2.6,name=None):
    """shallow domed cap: skirt height h, flat centre, soft shoulder; opens toward -d"""
    a=np.radians(np.linspace(0,90,8)); R=min(h*.75,h-t-.25); out=[(r,0)]+[(r-R+R*math.cos(x),h-R+R*math.sin(x)) for x in a]+[(r*.55,h+crown*.75),(0,h+crown)]
    inn=[(0,h+crown-t),(r*.55,h+crown*.75-t)]+[(r-t-R+R*math.cos(x),h-t-R+R*math.sin(x)) for x in a[::-1]]+[(r-t,0)]
    return rev(out+inn,o,d)
def sector(o,d,x,a0,a1,R,L,n=24):
    """wedge solid about axis d (angles in deg from direction x), radius R, length L centred on o"""
    pl=cq.Plane(origin=tuple(np.array(o,float)-np.array(d,float)*L/2),normal=tuple(d),xDir=tuple(x)); A=np.radians(np.linspace(a0,a1,n)); return W(pl).polyline([(0,0)]+[(R*math.cos(q),R*math.sin(q)) for q in A]).close().extrude(L)
def slot(c,w,h,L,plane='XZ',r=None):
    w_=W(plane,origin=tuple(c)).rect(w,h).extrude(L/2,both=True); return w_.edges({'XZ':'|Y','YZ':'|X','XY':'|Z'}[plane]).fillet((r or min(w,h)*.49)) 
def big(s): 
    q=val(s).Solids(); return W(obj=max(q,key=lambda k:k.Volume()))
def pieces(s): return sorted(val(s).Solids(),key=lambda k:-k.Volume())
