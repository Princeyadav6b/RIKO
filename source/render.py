"""Blender Cycles renders: render.py <shot> [quality]. Needs bpy. Writes /tmp/body/r_<shot>.png (+ label positions json)"""
import sys, os, json, math, numpy as np
sys.path.insert(0,'/tmp/head'); import bpy, bmesh, mathutils
import bl; from kin import fk
from wires_mesh import load as wires, tube_mesh
R=json.load(open('/tmp/body/reg.json')); M='/tmp/body/m/'; BG=(.93,.93,.92); k=sys.argv[1]; q=float(sys.argv[2]) if len(sys.argv)>2 else 1.; SKIN=('cover','skin')
_NK=[None]
def true_normals(o,t=None):
    """glass visor: loop normals from the real surface instead of the triangles"""
    from scipy.spatial import cKDTree
    if _NK[0] is None: d=np.load('/tmp/body/w/visor_nrm.npz'); _NK[0]=(cKDTree(d['p']),d['n'])
    K,N=_NK[0]; me=o.data; c=np.zeros(len(me.vertices)*3,np.float32); me.vertices.foreach_get('co',c); c=c.reshape(-1,3).astype(float)*100; Q=np.eye(3) if t is None else t[:3,:3]; c=c if t is None else (c-t[:3,3])@Q
    w,i=K.query(c,k=4); w=1/(w+.02); n=(N[i]*w[...,None]).sum(1); n/=np.linalg.norm(n,axis=1)[:,None]; n=n@Q.T; L=np.zeros((len(me.loops),3))
    for p in me.polygons:
        fn=np.array(p.normal)
        for l in p.loop_indices: a=n[me.loops[l].vertex_index]; d=a@fn; L[l]=a if d>.8 else -a if d<-.8 else fn
    me.normals_split_custom_set(L.tolist())
def obj(n,v,f,m):
    me=bpy.data.meshes.new(n); me.vertices.add(len(v)); me.vertices.foreach_set('co',(np.asarray(v,np.float32)/100.).ravel()); me.loops.add(f.size); me.loops.foreach_set('vertex_index',f.ravel().astype(np.int32)); me.polygons.add(len(f)); me.polygons.foreach_set('loop_start',np.arange(0,f.size,3)); me.update(); me.validate()
    b=bmesh.new(); b.from_mesh(me); bmesh.ops.remove_doubles(b,verts=b.verts,dist=1e-5); b.to_mesh(me); b.free(); me.shade_smooth(); me.set_sharp_from_angle(angle=math.radians(28)); o=bpy.data.objects.new(n,me); bpy.context.collection.objects.link(o); me.materials.append(m); return o
GLOW={'head_display_eyes':3.2,'v3_ear_light':1.6,'status_light_chest':1.8}
def body(show=lambda r:True,alpha=lambda r:None,pose=None,move=lambda r:None):
    T=fk(pose) if pose else None; C={}
    for r in R:
        if not show(r): continue
        d=np.load(M+r['name']+'.npz'); v,f=d['v'].astype(float),d['f']
        if not len(f): continue
        if T: t=T[r['link']]; v=v@t[:3,:3].T+t[:3,3]
        mv=move(r)
        if mv is not None: v=v+np.array(mv)
        a=alpha(r); a=r['alpha'] if a is None else a; key=(tuple(r['color']),r['rough'],r['metal'],a,GLOW.get(r['name'].rstrip('LR').rstrip('_'),0))
        if key not in C: C[key]=bl.mat(dict(r,name=r['name'].replace('head_',''),color=[min(1,c) for c in r['color']]),a)
        if key[-1]: b=C[key].node_tree.nodes['Principled BSDF']; b.inputs['Emission Color'].default_value=(.45,.85,1.,1); b.inputs['Emission Strength'].default_value=key[-1]
        o=obj(r['name'],v,f,C[key])
        if r['name'].startswith('v3_head_visor') and mv is None: true_normals(o,T[r['link']] if T else None)
def harness(sel=lambda w:True,fat=1.,pose=None,box=None,sleeve=False):
    from wflex import bend
    C={}
    for w in wires():
        if not sel(w): continue
        p=np.array(bend(w,pose) if pose else w['pts'])
        if box:                                              # keep only the first run of points inside the box
            i=np.all((p>box[0])&(p<box[1]),1); k_=np.nonzero(i)[0]
            if len(k_)<3: continue
            e=k_[0]
            while e+1<len(p) and i[e+1]: e+=1
            p=p[k_[0]:e+1]
            if len(p)<3: continue
        v,f,_=tube_mesh(p,w['od']/2*fat); c=tuple(w['color']) if not sleeve else (.012,.012,.014)      # limb cables run in black braided sleeve
        if c not in C: C[c]=bl.mat(dict(name='wire',color=[min(1,x*1.3+.01) for x in c],rough=.45,metal=0.,alpha=1.))
        obj('w%d'%w['id'],v,f,C[c])
def studio(z,s):
    for loc,sz,p in(((-4.5,-6,5),3.,820),((5.5,-4.5,1.5),3.5,330),((1.5,5,5),2.5,700),((-6,2,1),1.5,260)): bl.light([loc[0]*s,loc[1]*s,z/100+loc[2]*s],sz*s,p*s*s,(0,0,z/100))
def soft(keep=(1,)):
    """only some lamps show up as reflections in the black visor"""
    for i,o in enumerate([o for o in bpy.data.objects if o.type=='LIGHT']): o.visible_glossy=i in keep
def cen(n): v=np.load(M+n+'.npz')['v']; return ((v.max(0)+v.min(0))/2).astype(float).tolist()
def shot(az,el,z,H,lens=85,xy=(0,0),w=900,h=1400,spp=64):
    """az 0 = front, + = robot's left side; z = look-at height, H = visible height in mm"""
    bl.setup(int(w*q),int(h*q),int(spp*min(q,1)),BG); a,e=math.radians(az),math.radians(el); dist=H/100*lens/36*(max(w,h)/h); d=np.array([math.sin(a)*math.cos(e),-math.cos(a)*math.cos(e),math.sin(e)]); return lambda: bl.camera((np.array([xy[0]/100,xy[1]/100,z/100])+d*dist).tolist(),(xy[0]/100,xy[1]/100,z/100),lens)
def done(P=None):
    if P: bl.label(R,P,f'/tmp/body/r_{k}.json')
    f=f'/var/tmp/r_{k}.blend'; bpy.ops.wm.save_as_mainfile(filepath=f,compress=False); sys.stdout.flush()
    os.execv(sys.executable,[sys.executable,os.path.join(os.path.dirname(os.path.abspath(__file__)),'render2.py'),f,f'/tmp/body/r_{k}.png'])
CB=((-134,-150,1060),(134,160,1490)); S=lambda r:r['group'] in SKIN or r['name']=='neck_boot_TPU'
STAND=dict(sh_roll_L=-12,sh_roll_R=12,farm_L=-18,farm_R=-18)
if k=='hero': c=shot(-28,6,885,1900); body(pose=STAND); harness(pose=STAND,sleeve=True); studio(885,2.4); soft(); c(); done()
if k=='back': c=shot(152,6,885,1900); body(pose=STAND); harness(pose=STAND,sleeve=True); studio(885,2.4); soft(); c(); done()
if k=='frame': c=shot(-28,6,885,1900); body(show=lambda r:not S(r) and r['group']!='eye'); harness(); studio(885,2.4); c(); done()
if k=='ghost': c=shot(0,2,885,1880,w=1000); body(alpha=lambda r:.13 if S(r) else None); harness(fat=1.5); studio(885,2.4); c(); done()
if k=='walk':
    import mujoco; m=mujoco.MjModel.from_xml_path('/tmp/body/humanoid_v3_mujoco.xml'); Q=np.load('/tmp/body/tr_walk_500.npz')['Q']; from kin import J
    A={n:m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in J}; hip=np.degrees(Q[:,A['thigh_L']]-Q[:,A['thigh_R']]); i=int(np.argmin(hip)); p={n:float(np.degrees(Q[i,a])) for n,a in A.items()}; p['sh_roll_L']=-12; p['sh_roll_R']=12
    c=shot(-55,5,885,1900,w=1000); body(pose=p); harness(pose=p,sleeve=True); studio(885,2.4); c(); done()
if k=='wave': c=shot(-20,4,985,2180,w=1300,xy=(-90,0)); WV=dict(STAND,sh_roll_R=82,uarm_R=-86,farm_R=-96,neck_yaw=-10); body(pose=WV); harness(pose=WV,sleeve=True); studio(885,2.4); soft(); c(); done()
if k=='chest':
    c=shot(-24,14,1255,560,w=1250,h=1150); body(show=lambda r:not S(r) and r['link'] in('torso','torso_L','torso_R','neck_yaw') and r['name'] not in('chest_camera',)); harness(lambda w:w['id']<1000,box=CB); studio(1255,.8); c(); done({n:cen(n) for n in [r['name'] for r in R if r['link'] in('torso','torso_L','torso_R') and r['group'] not in('cover','frame')]})
if k=='chestback':
    c=shot(155,14,1255,560,w=1250,h=1150); body(show=lambda r:not S(r) and r['link'] in('torso','torso_L','torso_R','neck_yaw')); harness(lambda w:w['id']<1000,box=CB); studio(1255,.8); c(); done({n:cen(n) for n in [r['name'] for r in R if r['link'] in('torso','torso_L','torso_R') and r['group'] not in('cover','frame')]})
if k in('head','headback'): c=shot(-52 if k=='head' else -152,10,1640,300,w=1250,h=1250,lens=100); body(show=lambda r:(r['name'].startswith('head_') or r['link'] in('neck_yaw','head','jaw')) and not S(r)); harness(lambda w:w['id']>=1000 or w['name'].startswith(('Head','Neck')),1.2); studio(1640,.62); c(); done()
if k=='leg':
    AX={'gear_ring':46,'gear_sun':70,'gear_planets':100,'gear_pins':130,'bearing_gear':160,'thigh_plate_outer':200,'shin_plate_outer':215,'bolts_thigh':250,'bolts_shin':285,'cover_':0,'ankle_crank_A':300,'ankle_rod_A':300,'plug':0}
    def mv(r):
        n=r['name']
        if n.startswith('motor_hip_pitch') or n.startswith('flange_hip_pitch') or 'hip_roll' in n or 'hip_yaw' in n: return (0,0,0)
        for a,b in AX.items():
            if n.startswith(a): return (b,0,0)
        if n.startswith(('thigh_plate_inner','bearing_hip_support')): return (-70,0,0)
        if n.startswith(('shin_plate_inner','bearing_knee_support')): return (-90,0,0)
        if n.startswith('ankle_crank_B') or n.startswith('ankle_rod_B'): return (-150,0,0)
        if n.startswith('motor_ankle_B') or n.startswith('flange_ankle_B'): return (-60,0,0)
        return (0,0,0)
    c=shot(58,10,500,1120,w=1250,h=1300,xy=(170,30)); body(show=lambda r:not S(r) and r['link'].endswith('_L') and r['link'].split('_')[0] in('hip','thigh','shin','ankle','foot','crankA','crankB','rodA','rodB','pelvis0') or r['name']=='foot_rubber_L',move=mv); studio(500,1.5); c(); done()
STAND2=dict(STAND)
if k=='face': c=shot(0,1,1632,330,w=1000,h=1160,lens=110); body(show=lambda r:r['link'] in('head','jaw','neck_yaw','torso')); studio(1640,.62); soft(); c(); done()
if k=='face34': c=shot(-38,5,1632,330,w=1000,h=1160,lens=110); body(show=lambda r:r['link'] in('head','jaw','neck_yaw','torso')); studio(1640,.62); soft(); c(); done()

if k=='zoom': a=[float(x) for x in sys.argv[3].split(',')]; c=shot(a[0],a[1],a[2],a[3],w=1100,h=1000,xy=(a[4],a[5]) if len(a)>4 else (0,0)); body(pose=STAND); harness(pose=STAND,sleeve=True); studio(885,2.4); soft(); c(); done()
