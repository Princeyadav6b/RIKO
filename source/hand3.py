"""BrainCo Revo 2 hand from the maker's Apache-2.0 model (github.com/BrainCoTech/revo2_description). Written as mesh + light faceted solid."""
from lib import *
import trimesh, fast_simplification as fs, xml.etree.ElementTree as ET
from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid
from OCP.TopoDS import TopoDS; from OCP.TopExp import TopExp_Explorer; from OCP.TopAbs import TopAbs_SHELL; from OCP.gp import gp_Pnt; from OCP.BRepLib import BRepLib
SRC=os.environ.get('REVO2','/var/tmp/v3/revo2'); ax,ay=SH[0],SH[1]; ZB=816.2
POSE={'thumb_metacarpal_joint':.55,'thumb_proximal_joint':.16,'thumb_distal_joint':.18,'index_proximal_joint':.16,'index_distal_joint':.24,'middle_proximal_joint':.20,'middle_distal_joint':.27,'ring_proximal_joint':.24,'ring_distal_joint':.30,'pinky_proximal_joint':.28,'pinky_distal_joint':.34}
def rpy(r,p,y): return trimesh.transformations.euler_matrix(r,p,y,'sxyz')
def solid_of(V_,F_):
    sew=BRepBuilderAPI_Sewing(1e-3)
    for t in F_:
        a,b,c=V_[t]
        if np.linalg.norm(np.cross(b-a,c-a))<1e-5: continue
        w=BRepBuilderAPI_MakePolygon(*[gp_Pnt(*map(float,q)) for q in(a,b,c)],True).Wire(); sew.Add(BRepBuilderAPI_MakeFace(w,True).Face())
    sew.Perform(); e=TopExp_Explorer(sew.SewedShape(),TopAbs_SHELL); o=[]
    while e.More():
        s=BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(e.Current())).Solid(); BRepLib.OrientClosedSolid_s(s); o.append(cq.Solid(s)); e.Next()
    return o
for side,sg,nm in(('left',1,'L'),):
    r=ET.parse(f'{SRC}/urdf/revo2_{side}_hand.urdf').getroot(); base=np.eye(4); base[:3,:3]=np.diag([-1.,1.,-1.])      # fingers down, palm to the body
    T={f'{side}_hand_base_link':base}
    js=[(j,j.find('parent').get('link'),j.find('child').get('link')) for j in r.findall('joint')]
    while js:
        for q in list(js):
            j,p,c=q
            if p in T:
                o=j.find('origin'); M_=rpy(*map(float,(o.get('rpy') or '0 0 0').split())); M_[:3,3]=[float(x)*1000 for x in o.get('xyz').split()]; n=j.get('name').replace(side+'_',''); a=j.find('axis')
                if j.get('type')!='fixed' and a is not None: M_=M_@trimesh.transformations.rotation_matrix(POSE.get(n,0.),[float(x) for x in a.get('xyz').split()])
                T[c]=T[p]@M_; js.remove(q)
    G={'palm':[],'fingers':[],'pads':[]}
    for l in r.findall('link'):
        m=l.find('visual/geometry/mesh')
        if m is None: continue
        n=l.get('name'); t=trimesh.load(f'{SRC}/meshes/revo2_{side}_hand/'+os.path.basename(m.get('filename'))); t.apply_scale(1000); t.merge_vertices(digits_vertex=3); o=l.find('visual/origin')
        if o is not None: M_=rpy(*map(float,(o.get('rpy') or '0 0 0').split())); M_[:3,3]=[float(x)*1000 for x in (o.get('xyz') or '0 0 0').split()]; t.apply_transform(M_)
        t.apply_transform(T[n]); t.apply_translation([sg*ax,ay,ZB]); G['palm' if 'base' in n else 'pads' if 'touch' in n else 'fingers'].append(t)
    for k,(c,mass,nf,ns,ro) in {'palm':((.030,.032,.036),238,14000,900,.38),'fingers':((.045,.047,.052),131,22000,1700,.42),'pads':((.012,.013,.015),14,3600,500,.85)}.items():
        vs,fs_,sol,off=[],[],[],0; tot=sum(len(t.faces) for t in G[k])
        for t in G[k]:
            f=max(.02,min(.99,1-nf/tot)); v,fa=fs.simplify(np.array(t.vertices,np.float32),np.array(t.faces,np.int32),f); vs.append(v); fs_.append(fa+off); off+=len(v)
            if k=='palm':
                for za,zb in((721.2,742.2),(742.2,767.2),(767.2,792.2),(792.2,816.3)):
                    w=t.vertices[(t.vertices[:,2]>=za-1)&(t.vertices[:,2]<=zb)]; h=trimesh.convex.convex_hull(w); v2,f2=fs.simplify(np.array(h.vertices,np.float32),np.array(h.faces,np.int32),max(0.,1-220/len(h.faces))); sol+=solid_of(v2,f2)
                continue
            h=t.convex_hull; v2,f2=fs.simplify(np.array(h.vertices,np.float32),np.array(h.faces,np.int32),max(0.,1-max(60,ns*len(t.faces)/tot)/len(h.faces)))
            q=trimesh.Trimesh(v2,f2); sol+=solid_of(np.array(q.vertices),np.array(q.faces))
        V0,F0=np.concatenate(vs).astype(np.float32),np.concatenate(fs_).astype(np.int32); s0=comp(*sol)
        for nm,s,v,f in(('L',s0,V0,F0),('R',s0.mirror('YZ'),V0*np.float32([-1,1,1]),F0[:,::-1])):
            name=f'hand_revo2_{k}_{nm}'; s.exportBrep(Q+name+'.brep'); np.savez('/tmp/body/m/'+name+'.npz',v=v,f=f)
            REG.append(dict(name=name,link='hand_'+nm,group='hand',color=c,rough=ro,metal=.3 if k!='pads' else 0.,alpha=1.,vol=abs(s.Volume())/1000,mass=mass,mesh=1)); print(name,len(f),v.min(0).round(1),v.max(0).round(1),'solids',len(sol),round(s.Volume()/1000,1))
save()
