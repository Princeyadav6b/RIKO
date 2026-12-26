"""Shared CAD helpers. Frame: X lateral (+X = robot left), -Y = front, Z up, ground z=0, mm."""
import cadquery as cq, numpy as np, json, math, os
from cadquery import Vector as V, Workplane as W
Q='/tmp/body/q/'; REG=[]
WHITE=(.80,.80,.785); DARK=(.045,.05,.055); BLK=(.012,.012,.014); ALU=(.040,.042,.046); STEEL=(.30,.31,.33); MOT=(.026,.027,.030); CFP=(.018,.019,.021); PCB=(.01,.13,.06); PCBB=(.01,.03,.14); RED=(.55,.02,.015); ORG=(.75,.22,.02); COP=(.72,.33,.16); BLUE=(.02,.10,.42); GOLD=(.65,.48,.18); GRY=(.18,.19,.2); CELL=(.05,.25,.42); RUB=(.02,.02,.021)
# ---- joint centres (left side), mm ----
HIP=(94.,30.,870.); KNEE=(94.,30.,475.); ANK=(94.,30.,80.); WAIST=(0.,30.,1098.); SH=(192.,35.,1415.); ELB=(192.,35.,1140.); WRP=(192.,35.,908.); WRR=(192.,35.,847.); NECK=(0.,4.,1402.); HEAD0=1637.4456
def val(s): return s.val() if hasattr(s,'val') and s.size()==1 else (cq.Compound.makeCompound([x for x in s.vals()]) if hasattr(s,'vals') else s)
def comp(*s): 
    o=[]
    for a in s:
        for b in (a if isinstance(a,(list,tuple)) else [a]): o+= [val(b)]
    return cq.Compound.makeCompound(o)
def add(name,shape,link,group,color,rho=2.75,mass=None,rough=.45,metal=0.,alpha=1.,mirror=False):
    s=val(shape) if not isinstance(shape,(list,tuple)) else comp(*shape)
    for nm,lk,sh in ([(name,link,s)] if not mirror else [(name+'_L',link+'_L',s),(name+'_R',link+'_R',s.mirror('YZ'))]):
        sh.exportBrep(Q+nm+'.brep'); v=sh.Volume()/1000
        REG.append(dict(name=nm,link=lk,group=group,color=color,rough=rough,metal=metal,alpha=alpha,vol=v,mass=mass if mass is not None else v*rho))
        if v<=0 or not sh.isValid(): print('!! check',nm,round(v,2),sh.isValid())
def bx(x0,x1,y0,y1,z0,z1): return W('XY').box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))
def cyl(r,p,d,L,r2=0):
    w=W(cq.Plane(origin=tuple(p),normal=tuple(d))).circle(r)
    if r2: w=w.circle(r2)
    return w.extrude(L)
def place(s,o,z,x):
    pl=cq.Plane(origin=tuple(o),normal=tuple(z),xDir=tuple(x)); return val(s).moved(cq.Location(pl))
def holes(w,face_z,pcd,n,d,depth,a0=0): return w.cut(W('XY').workplane(offset=face_z).polarArray(pcd/2,a0,360,n).circle(d/2).extrude(-depth))
# ---- actuators, simplified from the vendor STEP envelope; output face z=0, output direction +Z ----
MOTOR={ #  flange_r,flange_h, body_r,body_len, ear_r, rear_r,total, mount_pcd,nm, flange_pcd,nf,df, mass g, rated, peak, kt(Nm/Arms), Rline
'RS04':(27.5,3.5,60,39,None,50,56,106,10,36,9,5,1420,40,120,2.1,.16,200),
'RS03':(35,2,49,40,53,39.8,56,98,8,30.4,9,4,900,20,60,2.36,.39,195),
'RS06':(26,1.5,41,33,44,35,50.5,82,8,24,6,4,621,11,36,1.09,None,480),
'RS00':(21,1.5,28.5,44,None,24,51,53,6,27,6,3,310,5,14,1.48,None,315),
'RS05':(17,1.5,23,40,None,19,46,41.6,8,24,6,3,191,1.8,5.5,.94,None,480),
'10P':(17.1,1.5,28.5,43.8,None,25.8,60.6,51,6,27,6,4,460,9.5,42,3.73,1.41,125)}
_s=lambda a,n,st:[a+st*i for i in range(n)]
# bolt patterns read from the RobStride STEP files. F: output flange (pcd, angles, tap dia, clearance), M: front mounting, B: rear mounting (z of the rear face)
PAT={'RS04':dict(F=(36,[45,75,105,165,195,225,285,315,345],4.2,5.5),M=(106,_s(21,10,36),3.3,4.5),B=(106,_s(21,10,36),3.3,4.5,-42.5)),
'RS03':dict(F=(30.4,_s(0,6,60),3.3,4.5),M=(98,_s(22.5,8,45),3.3,4.5),B=(98,[22.5,157.5,202.5,337.5],3.3,4.5,-42.)),
'RS06':dict(F=(24,_s(30,6,60),3.3,4.5),M=(82,_s(22.5,8,45),2.5,3.4),B=(82,[67.5,112.5,247.5,292.5],2.5,3.4,-34.5)),
'RS00':dict(F=(27,_s(30,6,60),2.5,3.4),M=(53,_s(30,6,60),2.5,3.4),B=None),
'RS05':dict(F=(24,_s(0,6,60),3.3,4.5),M=(41.6,_s(22.5,8,45),2.5,3.4),B=None),
'10P':dict(F=(27,_s(0,6,60),3.3,4.5),M=(51,_s(0,6,60),3.3,4.5),B=None)}
def pat(pcd,ang,d,z0,z1): return comp(*[cyl(d/2,(pcd/2*math.cos(math.radians(a)),pcd/2*math.sin(math.radians(a)),z0),(0,0,1),z1-z0) for a in ang])
MATES={}
def motor(k):
    fr,fh,br,bl,er,rr,T,mp,nm,fp,nf,df=MOTOR[k][:12]
    b=W('XY').workplane(offset=-fh).circle(br).extrude(-bl).edges().chamfer(1.2)
    if er:
        for i in range(nm):
            a=math.radians(22.6+45*i if nm==8 else 360/nm*i); b=b.union(cyl(5,(mp/2*math.cos(a),mp/2*math.sin(a),-fh),(0,0,-1),bl*.35))
    b=b.cut(W('XY').workplane(offset=-fh).circle(fr+1).extrude(-2.2))
    for i in range(3): z=-fh-bl*(.52+.13*i); b=b.cut(W('XY').workplane(offset=z).circle(br+3).circle(br-1.3).extrude(-bl*.055))
    p=PAT[k]; b=b.cut(W(obj=pat(p['M'][0],p['M'][1],p['M'][2],-fh-9,-fh+1)))
    b=b.union(W('XY').workplane(offset=-fh-bl).circle(rr).extrude(-(T-fh-bl)).faces('<Z').edges().fillet(1.5))
    f=W('XY').circle(fr).extrude(-fh-2).edges('>Z').chamfer(.5); f=f.cut(W(obj=pat(p['F'][0],p['F'][1],p['F'][2],-fh-1,1))).cut(W('XY').circle(fr*.22).extrude(-2))
    c=W('XY').workplane(offset=-T+6).center(rr-7,0).rect(13,8).extrude(-9).union(W('XY').workplane(offset=-T+6).center(rr-7,10).rect(6,8).extrude(-8))
    if p['B']: b=b.cut(W(obj=pat(p['B'][0],p['B'][1],p['B'][2],p['B'][4]-1,p['B'][4]+9)))
    return val(b),val(f),val(c)
def put_motor(name,k,o,z,x,hlink,olink,mirror=True):
    b,f,c=[place(s,o,z,x) for s in motor(k)]; m=MOTOR[k][12]; MATES[name]=dict(k=k,o=list(map(float,o)),z=list(z),x=list(x),hlink=hlink,olink=olink,mirror=bool(mirror))
    add('motor_'+name+'_'+k,b,hlink,'motor',MOT,mass=m*.9,rough=.38,metal=.55,mirror=mirror); add('flange_'+name,f,olink,'motor',ALU,mass=m*.09,rough=.3,metal=.9,mirror=mirror); add('plug_'+name,c,hlink,'motor',BLK,mass=m*.01,rough=.5,mirror=mirror)
def bolts(pts,d,r=2.8,h=2.6): 
    """socket-head cap screws, heads only"""
    dv=V(*d); o=[]
    for p in pts: o.append(val(cyl(r,p,d,h).cut(cyl(r*.5,tuple(V(*p)+dv*(h*.45)),d,h))))
    return o
def csk(p,d,L,r=2.75,R=5.2):
    """countersunk clearance hole from face point p into direction d"""
    d=V(*d).normalized(); return cq.Solid.makeCylinder(R,1,V(*p)-d,d).fuse(cq.Solid.makeCone(R,r,R-r,V(*p),d),cq.Solid.makeCylinder(r,L+2,V(*p)-d,d)).Solids()[0]
def ring_pts(c,axis,x,r,n,a0=0):
    pl=cq.Plane(origin=tuple(c),normal=tuple(axis),xDir=tuple(x)); return [tuple(pl.toWorldCoords((r*math.cos(math.radians(a0+360/n*i)),r*math.sin(math.radians(a0+360/n*i)))).toTuple()) for i in range(n)]
# ---- lofted shells from super-ellipse sections ----
def section(cx,cy,z,a,bf,bb,n=2.6,N=28):
    """half width a, front depth bf (toward -Y), back depth bb"""
    t=np.linspace(0,2*np.pi,N,endpoint=False)+np.pi/N; c,s=np.cos(t),np.sin(t); f=lambda q:np.sign(q)*np.abs(q)**(2/n)
    return [V(cx+a*f(u),cy+(bb if w>0 else bf)*f(w),z) for u,w in zip(c,s)]
def loft(secs,off=0.,N=28,ruled=False):
    ws=[]
    for i,(cx,cy,z,a,bf,bb,n) in enumerate(secs):
        e=cq.Edge.makeSpline(section(cx,cy,z,max(a-off,1),max(bf-off,1),max(bb-off,1),n,N),periodic=True); ws.append(cq.Wire.assembleEdges([e]))
    return cq.Solid.makeLoft(ws,ruled)
def shell(secs,t=2.4,cap=None):
    """open tube shell; cap='top'/'bottom' closes one end"""
    o=loft(secs); z0,z1=secs[0][2],secs[-1][2]; k=1 if z1>z0 else -1; s=[list(x) for x in secs]
    s[0][2]-=(-t if cap=='bottom' else .5)*k; s[-1][2]+=(-t if cap=='top' else .5)*k
    return o.cut(loft([tuple(x) for x in s],t))
def save(f='/tmp/body/reg.json',merge=True):
    import os as _o; _f='/tmp/body/mates.json'; _m=json.load(open(_f)) if _o.path.exists(_f) else {}; _m.update(MATES); json.dump(_m,open(_f,'w'),indent=1)
    old=[] 
    if merge and os.path.exists(f): old=[r for r in json.load(open(f)) if r['name'] not in {q['name'] for q in REG}]
    json.dump(old+REG,open(f,'w'),indent=0); print(len(REG),'parts written,',round(sum(r['mass'] for r in REG)/1000,2),'kg; total',len(old+REG),round(sum(r['mass'] for r in old+REG)/1000,2),'kg')
# ---- 2.5:1 planetary booster (sun 48T, 6 planets 12T, ring 72T, module 1.25) between RS04 output (z=0) and output plate (z=12.3) ----
GR=2.5; GT=12.3
def gear(z,m=1.25,h0=0.,h1=10.,internal=False,bore=0,ro=0,phase=0.):
    rp=z*m/2; ra,rf=(rp-m*.95,rp+m*1.2) if internal else (rp+m*.95,rp-m*1.2); p=2*math.pi/z; pts=[]
    for i in range(z):
        a=i*p+phase
        for r,k in((rf,-.36),(ra,-.13),(ra,.13),(rf,.36)): pts.append((r*math.cos(a+k*p),r*math.sin(a+k*p)))
    w=W('XY').workplane(offset=h0).polyline(pts).close().extrude(h1-h0)
    if internal: return W('XY').workplane(offset=h0).circle(ro).extrude(h1-h0).cut(w)
    return w.cut(W('XY').workplane(offset=h0-1).circle(bore).extrude(h1-h0+2)) if bore else w
def put_booster(name,o,z,x,hlink,olink):
    ring=gear(72,h0=-.2,h1=10.2,internal=True,ro=51.).union(W('XY').workplane(offset=-3.4).circle(58).circle(47.5).extrude(4.6)); ring=ring.cut(W('XY').workplane(offset=-5).polarArray(60.5,3,360,10).circle(8.6).extrude(4.55)).cut(W('XY').workplane(offset=-5).polarArray(53,21,360,10).circle(2.25).extrude(10)).cut(W('XY').workplane(offset=-.8).polarArray(53,21,360,10).circle(3.6).extrude(3.4))
    sun=gear(48,h0=.2,h1=10.2,bore=13).cut(W('XY').workplane(offset=5.4).circle(26.4).circle(22.6).extrude(9)).cut(W('XY').workplane(offset=4.6).polarArray(17.9,0,360,3).circle(3.4).extrude(9)).cut(W(obj=pat(36,PAT['RS04']['F'][1],5.5,-1,12))); pl=[val(gear(12,h0=.4,h1=10.2,bore=3.05,phase=math.pi/12)).moved(cq.Location(V(37.5*math.cos(i*math.pi/3),37.5*math.sin(i*math.pi/3),0),V(0,0,1),i*60*(1+4))) for i in range(6)]
    pin=[W('XY').workplane(offset=.4).center(37.5*math.cos(i*math.pi/3),37.5*math.sin(i*math.pi/3)).circle(3).extrude(GT+4) for i in range(6)]
    br=W('XY').workplane(offset=3.2).circle(58.5).circle(51.2).extrude(GT-3.4)
    f=lambda s:place(s,o,z,x)
    add('gear_ring_'+name,f(ring),hlink,'gear',STEEL,rho=7.8,metal=1.,rough=.3,mirror=True); add('gear_sun_'+name,f(sun),hlink,'gear',GOLD,rho=7.8,metal=1.,rough=.3,mirror=True)
    add('gear_planets_'+name,comp(*[f(p) for p in pl]),olink,'gear',STEEL,rho=7.8,metal=1.,rough=.25,mirror=True); add('gear_pins_'+name,comp(*[f(p) for p in pin]),olink,'gear',STEEL,rho=7.8,metal=1.,mirror=True); add('bearing_gear_'+name,f(br),olink,'gear',STEEL,rho=5.,metal=1.,rough=.2,mirror=True)
