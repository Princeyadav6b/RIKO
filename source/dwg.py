"""2D drawings: (1) general arrangement with hidden lines removed, (2) true-size cut outlines of the flat plates. DXF R2010, mm, 1:1"""
import ezdxf, numpy as np, json, os, math, cadquery as cq
from ezdxf.enums import TextEntityAlignment as TA
from trimesh.ray.ray_pyembree import RayMeshIntersector; import trimesh
from collections import defaultdict
from kin import J
OUT='/home/user/humanoid_v3/CAD_2D/'; os.makedirs(OUT,exist_ok=True); R=json.load(open('/tmp/body/reg.json')); TOP=1766
def hlr(parts,d,x):
    """visible feature edges of the meshes seen along -d (d points to the viewer)"""
    d,x=np.array(d,float),np.array(x,float); y=np.cross(d,x); Vs,Fs,n,E=[],[],0,[]
    for r in parts:
        z=np.load('/tmp/body/m/'+r['name']+'.npz'); v,f=z['v'].astype(float),z['f']
        if not len(f): continue
        Vs.append(v);Fs.append(f+n);n+=len(v)
        if r.get('head') and r['group'] in('servo','sensor') and np.ptp(v,0).max()<8: continue
        _,ix,inv=np.unique(np.round(v,2),axis=0,return_index=True,return_inverse=True); g=inv.ravel()[f]; u=v[ix]; g=g[(g[:,0]!=g[:,1])&(g[:,1]!=g[:,2])&(g[:,0]!=g[:,2])]
        N=np.cross(u[g[:,1]]-u[g[:,0]],u[g[:,2]]-u[g[:,0]]); L=np.linalg.norm(N,axis=1); N/=np.maximum(L,1e-9)[:,None]; M=defaultdict(list)
        for k in range(len(g)):
            for a,b in((0,1),(1,2),(2,0)): i,j=g[k,a],g[k,b]; M[(min(i,j),max(i,j))].append(k)
        for (i,j),k in M.items():
            fd=[N[q]@d for q in k]
            if max(fd)<.01: continue
            if len(k)==2: 
                c=N[k[0]]@N[k[1]]; sil=min(fd)<-.01
                if c>.87: continue
                nn=N[k[0]]+N[k[1]]
            else: nn=N[k].sum(0)
            E.append(np.r_[u[i],u[j],nn/max(np.linalg.norm(nn),1e-6)])
    E=np.array(E); ri=RayMeshIntersector(trimesh.Trimesh(np.vstack(Vs),np.vstack(Fs),process=False)); A,B,NN=E[:,:3],E[:,3:6],E[:,6:]; L=np.linalg.norm((B-A)-((B-A)@d)[:,None]*d,axis=1); k=np.clip(np.ceil(L/4),1,None).astype(int); keep=L>.35; id_=np.repeat(np.arange(len(E))[keep],k[keep]); t0=np.concatenate([np.arange(q)/q for q in k[keep]]); t1=np.concatenate([(np.arange(q)+1)/q for q in k[keep]])
    m=A[id_]+(B-A)[id_]*((t0+t1)/2)[:,None]+NN[id_]*.12+d*.35; vis=~ri.intersects_any(m,np.tile(d,(len(m),1))); out=set(); S=[]
    cur=None
    for q in np.nonzero(vis)[0]:                               # join neighbouring visible pieces of one edge
        e=id_[q]
        if cur and cur[0]==e and abs(cur[2]-t0[q])<1e-9: cur[2]=t1[q]
        else:
            if cur: S.append(cur)
            cur=[e,t0[q],t1[q]]
    S.append(cur); o=[]
    for e,a,b in S:
        p,q=A[e]+(B-A)[e]*a,A[e]+(B-A)[e]*b; w=((round(p@x,2),round(p@y,2)),(round(q@x,2),round(q@y,2))); key=tuple(sorted(w))
        if w[0]!=w[1] and key not in out: out.add(key); o.append(w)
    return o
def outlines(parts,d,x,px=.5):
    """visible outline of every part from a ray-cast part-ID map (closes the smooth covers, which have no feature edges)"""
    from skimage.measure import find_contours,approximate_polygon; from scipy.ndimage import gaussian_filter,label
    d,x=np.array(d,float),np.array(x,float); y=np.cross(d,x); Vs,Fs,pid,n=[],[],[],0
    for i,r in enumerate(parts):
        z=np.load('/tmp/body/m/'+r['name']+'.npz'); v,f=z['v'].astype(float),z['f']
        if len(f): Vs.append(v); Fs.append(f+n); n+=len(v); pid.append(np.full(len(f),i))
    V=np.vstack(Vs); pid=np.concatenate(pid); ri=RayMeshIntersector(trimesh.Trimesh(V,np.vstack(Fs),process=False)); u,w,far=V@x,V@y,(V@d).max()+10
    u0,w0=u.min()-4,w.min()-4; nu,nw=int((u.max()+4-u0)/px)+1,int((w.max()+4-w0)/px)+1; I=np.full((nw,nu),-1,np.int32); U=u0+np.arange(nu)*px
    for k in range(0,nw,200):
        q=np.arange(k,min(nw,k+200)); g=(U[None,:,None]*x+(w0+q*px)[:,None,None]*y+far*d).reshape(-1,3); t=ri.intersects_first(g,np.tile(-d,(len(g),1))); I[q]=np.where(t>=0,pid[t],-1).reshape(len(q),nu)
    o=[]
    for i in np.unique(I[I>=0]):
        r,c=np.nonzero(I==i)
        if len(r)<24: continue
        a,b,e,f=max(r.min()-5,0),r.max()+6,max(c.min()-5,0),c.max()+6; m=I[a:b,e:f]==i; lb,nl=label(m); cnt=np.bincount(lb.ravel()); m=m&(cnt[lb]>=16)
        for C in find_contours(gaussian_filter(m.astype(float),.9),.5):
            if len(C)<10: continue
            C=approximate_polygon(C,.38); o.append([(float(u0+(q[1]+e)*px),float(w0+(q[0]+a)*px)) for q in C])
    return o
def chain(seg):
    N=defaultdict(list); [(N[a].append(i),N[b].append(i)) for i,(a,b) in enumerate(seg)]; used=[0]*len(seg); out=[]
    for i in range(len(seg)):
        if used[i]: continue
        used[i]=1; P=list(seg[i])
        for end in(1,0):
            while True:
                p=P[-1] if end else P[0]; c=[j for j in N[p] if not used[j]]
                if len(N[p])!=2 or not c: break
                used[c[0]]=1; a,b=seg[c[0]]; q=b if a==p else a; P.append(q) if end else P.insert(0,q)
        out.append(P)
    return out
def new(txt,asz):
    doc=ezdxf.new('R2010',setup=True); doc.units=4
    for n,c,lw in(('OUTLINE',7,25),('INTERNAL',8,18),('DIM',1,13),('TEXT',7,18),('CENTER',3,13),('FRAME',7,35),('CUT',7,25)): doc.layers.add(n,color=c,lineweight=lw)
    doc.layers.get('CENTER').dxf.linetype='CENTER'; doc.header['$LTSCALE']=2; st=doc.dimstyles.duplicate_entry('EZDXF','BODY')
    for k,v in dict(dimtxt=txt,dimasz=asz,dimexo=6,dimexe=6,dimdec=1,dimscale=1,dimlfac=1,dimgap=txt*.25,dimtad=1,dimclrd=1,dimclre=1,dimclrt=1,dimpost='<>').items(): st.set_dxf_attrib(k,v)
    return doc,doc.modelspace()
def finish(doc,f,c,h,size,dpi=110):
    doc.set_modelspace_vport(height=h,center=c); doc.saveas(OUT+f); a=doc.audit(); print(f,round(os.path.getsize(OUT+f)/1e6,2),'MB audit errors',len(a.errors))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from ezdxf.addons.drawing import RenderContext,Frontend; from ezdxf.addons.drawing.matplotlib import MatplotlibBackend; from ezdxf.addons.drawing.config import Configuration,BackgroundPolicy,ColorPolicy
    d=ezdxf.readfile(OUT+f); fig=plt.figure(figsize=size); ax=fig.add_axes([0,0,1,1]); Frontend(RenderContext(d),MatplotlibBackend(ax),config=Configuration(background_policy=BackgroundPolicy.WHITE,color_policy=ColorPolicy.COLOR)).draw_layout(d.modelspace()); fig.savefig('/tmp/body/'+f.replace('.dxf','.png'),dpi=dpi); plt.close(fig)
def title(ms,x1,y0,w,h,lines,big):
    ms.add_lwpolyline([(x1-w,y0),(x1,y0),(x1,y0+h),(x1-w,y0+h)],close=True,dxfattribs=dict(layer='FRAME'))
    for i,s in enumerate(lines): ms.add_text(s,height=big if i==0 else big*.55,dxfattribs=dict(layer='TEXT')).set_placement((x1-w+big*.8,y0+h-big*1.7-i*big*1.25))
def general():
    ext=R; ins=[r for r in R if r['group'] not in('cover','skin','eye') ]; doc,ms=new(24,20); lat=lambda n:(lambda v:(v.min(0),v.max(0)))(np.load(f'/tmp/body/m/{n}.npz')['v'])
    F,Lf,B=((0,-1,0),(1,0,0)),((1,0,0),(0,1,0)),((0,1,0),(-1,0,0)); X=dict(front=0,left=950,back=1800,ifront=2800,ileft=3700)
    for k,(p,(d,x),t) in dict(front=(ext,F,'FRONT'),left=(ext,Lf,'LEFT SIDE'),back=(ext,B,'REAR'),ifront=(ins,F,'FRONT, COVERS OFF'),ileft=(ins,Lf,'LEFT SIDE, COVERS OFF')).items():
        if k in('left','ileft'): p=[r for r in p if not r['name'].endswith('_R')]
        C=chain(hlr(p,d,x)); O=outlines(p,d,x); print(k,len(C),'edges',len(O),'outlines'); C=C+O
        for P in C: ms.add_lwpolyline([(a+X[k],b) for a,b in P],dxfattribs=dict(layer='INTERNAL' if k[0]=='i' else 'OUTLINE'))
        ms.add_text(t,height=34,dxfattribs=dict(layer='TEXT')).set_placement((X[k],-120),align=TA.MIDDLE_CENTER)
    def lin(p1,p2,base,ang=0): ms.add_linear_dim(base=base,p1=p1,p2=p2,angle=ang,dimstyle='BODY',dxfattribs=dict(layer='DIM')).render()
    allv=np.vstack([np.array(lat(r['name'])) for r in R]); w=allv[:,0].max(); zt=allv[:,2].max(); y0,y1=allv[:,1].min(),allv[:,1].max(); print('overall W %.1f D %.1f H %.1f'%(2*w,y1-y0,zt))
    o=lambda n:J[n][1]
    lin((-w,870),(w,870),(0,1880)); lin((0,0),(0,zt),(-470,0),90); lin((o('sh_pitch_R')[0],1415),(o('sh_pitch_L')[0],1415),(0,1820)); lin((-94,80),(94,80),(0,-50))
    x=440; zs=[0,80,475,870,1098,1415,1637.4]
    for a,b in zip(zs,zs[1:]): lin((60,a),(60,b),(x,0),90)
    lin((214,1415),(214,1140),(360,0),90); lin((214,1140),(214,908),(360,0),90)
    X1=X['left']; lin((X1+y0,1200),(X1+y1,1200),(X1,1880)); f0,f1=lat('foot_rubber_L'); lin((X1+f0[1],10),(X1+f1[1],10),(X1,-50))
    for k,(u,v) in dict(front=(0,2),ifront=(0,2),left=(1,2),ileft=(1,2)).items():
        for n,j in J.items():
            if n=='jaw' or (k in('left','ileft') and n.endswith('_R')): continue
            a,b=X[k]+j[1][u],j[1][v]; ms.add_line((a-22,b),(a+22,b),dxfattribs=dict(layer='CENTER')); ms.add_line((a,b-22),(a,b+22),dxfattribs=dict(layer='CENTER')); ms.add_circle((a,b),9,dxfattribs=dict(layer='CENTER'))
    ms.add_lwpolyline([(-600,-560),(4080,-560),(4080,2020),(-600,2020)],close=True,dxfattribs=dict(layer='FRAME')); S=json.load(open('/tmp/body/sim.json'))
    title(ms,4080,-560,1560,370,['HUMANOID V3  GENERAL ARRANGEMENT','Units mm, model space 1:1, plot 1:6 on A1.  Date 2026-12-23','Overall %.0f W x %.0f D x %.0f H.  Mass approx %.1f kg'%(2*w,y1-y0,zt,S['total']),'29 joint motors + 2 bought hands (6 motors each).  Joint centres: green circles','Concept design. Not built or tested.'],44)
    for i,s in enumerate(('JOINT RANGE, DEG (LEFT SIDE)','WAIST YAW -60..60   NECK YAW -70..70   NECK PITCH -20..25','HIP YAW -30..25   HIP ROLL -35..4   HIP PITCH -100..22   KNEE 0..105','ANKLE PITCH -45..25   ANKLE ROLL -15..15','SHOULDER PITCH -170..45   ROLL -140..0   YAW -90..90   ELBOW -110..0','WRIST ROLL -90..90   WRIST PITCH -40..40   WRIST YAW -45..45')): ms.add_text(s,height=26,dxfattribs=dict(layer='TEXT')).set_placement((-540,-240-i*50))
    finish(doc,'Humanoid_V3_general_arrangement.dxf',(1740,730),2700,(28,15.4)); return dict(W=2*w,D=y1-y0,H=zt)
def plates():
    from tess import load; doc,ms=new(9,7); L=['thigh_plate_outer_L','thigh_plate_inner_L','shin_plate_outer_L','shin_plate_inner_L','chest_base_plate','chest_mid_plate','chest_side_plate_L','forearm_plate_outer_L','forearm_plate_inner_L','foot_sole_plate_L']; x=0; rec=[]
    for n in L:
        s=load(n); fs=[f for f in s.Faces() if f.geomType()=='PLANE']; f=max(fs,key=lambda f:f.Area()); nr=f.normalAt(); pl=cq.Plane(origin=f.Center().toTuple(),normal=nr.toTuple(),xDir=(0,1,0) if abs(nr.x)>.5 else (1,0,0)); q=lambda v:pl.toLocalCoords(cq.Vector(*v.toTuple()))
        bb=[q(e.positionAt(t)) for e in f.outerWire().Edges() for t in np.linspace(0,1,9)]; x0,y0=min(v.x for v in bb),min(v.y for v in bb); wd,ht=max(v.x for v in bb)-x0,max(v.y for v in bb)-y0; ox,oy=x-x0,-y0; thk=min((abs((g.Center()-f.Center()).dot(nr)),-g.Area()) for g in fs if abs(abs(g.normalAt().dot(nr))-1)<1e-6 and abs((g.Center()-f.Center()).dot(nr))>1.5 and g.Area()>f.Area()*.4)[0] if len(fs)>1 else 0; nh=0
        for w in [f.outerWire()]+f.innerWires():
            es=w.Edges(); 
            if len(es)==1 and es[0].geomType()=='CIRCLE': c=q(es[0].arcCenter()); ms.add_circle((c.x+ox,c.y+oy),es[0].radius(),dxfattribs=dict(layer='CUT')); nh+=1; continue
            for e in es:
                p=[q(e.positionAt(t)) for t in((0,1) if e.geomType()=='LINE' else np.linspace(0,1,max(9,int(e.Length()/1.0))))]; ms.add_lwpolyline([(v.x+ox,v.y+oy) for v in p],dxfattribs=dict(layer='CUT'))
        ms.add_linear_dim(base=(0,-22),p1=(x,0),p2=(x+wd,0),dimstyle='BODY',dxfattribs=dict(layer='DIM')).render(); ms.add_linear_dim(base=(x-20,0),p1=(x,0),p2=(x,ht),angle=90,dimstyle='BODY',dxfattribs=dict(layer='DIM')).render()
        for i,t in enumerate((n.replace('_L','').replace('_',' ').upper(),'t = %.1f mm, qty %d'%(thk,2 if n.endswith('_L') else 1),'%d round holes'%nh)): ms.add_text(t,height=9,dxfattribs=dict(layer='TEXT')).set_placement((x,-50-i*15))
        rec.append((n,round(wd,1),round(ht,1),round(thk,1),nh)); x+=max(wd,150)+75
    print(rec); H=520
    ms.add_lwpolyline([(-60,-200),(x,-200),(x,H),(-60,H)],close=True,dxfattribs=dict(layer='FRAME')); title(ms,x,-200,560,105,['HUMANOID V3  PLATES, CUT OUTLINES','Units mm, 1:1.  Layer CUT is the cutting path.  Right side parts are mirrored.','Material: carbon fibre plate (quasi-isotropic).  Edges, threads, pockets: see STEP'],14)
    finish(doc,'Humanoid_V3_plates.dxf',(x/2-30,160),900,(24,24*(H+200)/(x+60)))
if __name__=='__main__':
    D=general(); json.dump(D,open('/tmp/body/dims.json','w'),default=float); plates()
