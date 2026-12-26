"""Bring head V1 parts into the body frame + V2 changes (Gemini 335, weather parts). Head frame origin -> z=1637.4456"""
import sys, shutil; from lib import *
from tess import Q as _q
from OCP.BRep import BRep_Builder; from OCP.BRepTools import BRepTools; from OCP.TopoDS import TopoDS_Shape
H=json.load(open('/tmp/head/reg2.json')); L=cq.Location(V(0,0,HEAD0)); out=[]
drop={'depth_camera_D435i','depth_camera_front','depth_camera_lenses'}
G={'skin':'skin','eye':'eye','servo':'servo','sensor':'sensor','thermal':'thermal','compute':'compute','power':'power','frame':'frame','mech':'frame','mouth':'skin','audio':'sensor','neck':'frame'}
for r in H:
    if r['name'] in drop: continue
    s=TopoDS_Shape(); BRepTools.Read_s(s,'/tmp/head/q/'+r['name']+'.brep',BRep_Builder()); s=cq.Shape.cast(s).moved(L); n='head_'+r['name']; s.exportBrep(Q+n+'.brep')
    d=np.load('/tmp/head/m/'+r['name']+'.npz'); v=d['v'].copy(); v[:,2]+=HEAD0; np.savez('/tmp/body/m/'+n+'.npz',v=v.astype(np.float32),f=d['f'])
    out.append(dict(name=n,link='jaw' if r['name'] in('jaw','teeth_lower','lip_lower','jaw_arm_L','jaw_arm_R') else 'head',group=G[r['group']],color=r['color'],rough=r['rough'],metal=r['metal'],alpha=r['alpha'],vol=r['vol'],mass=r['mass'],head=1))
REG.extend(out)
z=HEAD0; q=lambda s:val(s).moved(L)
add('head_depth_camera_Gemini335',q(bx(-45,45,-79.5,-49.5,41,66).edges('|Y').fillet(11.5)),'head','sensor',(.12,.12,.13),mass=97,metal=.5)
add('head_depth_camera_front',q(bx(-44,44,-80.2,-79.5,42,65).edges('|Y').fillet(10.5)),'head','sensor',(.01,.01,.012),rho=1.3,rough=.05)
add('head_depth_camera_lenses',[q(cyl(3.6,(x,-80.9,53.5),(0,1,0),.6)) for x in(-25,25,8,-9)],'head','sensor',(.015,.02,.06),rho=2.4,rough=.03)
save()
