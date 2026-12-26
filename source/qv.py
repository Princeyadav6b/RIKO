"""quick ray-cast preview: qv.py out.png az el [zmin zmax] [hide=groups] [only=prefixes]"""
import numpy as np, json, sys, trimesh
from PIL import Image
from trimesh.ray.ray_pyembree import RayMeshIntersector as R
def scene(hide=(),only=(),reg=None,xf=None):
    Vs,Fs,C=[],[],[];n=0
    for r in reg or json.load(open('/tmp/body/reg.json')):
        if r['group'] in hide or (only and not any(r['name'].startswith(o) for o in only)): continue
        d=np.load('/tmp/body/m/'+r['name']+'.npz'); v,f=d['v'],d['f']
        if not len(f): continue
        if xf and r['link'] in xf: T=xf[r['link']]; v=v@T[:3,:3].T+T[:3,3]
        Vs.append(v);Fs.append(f+n);n+=len(v);C.append(np.tile(r['color'],(len(f),1)))
    return trimesh.Trimesh(np.vstack(Vs),np.vstack(Fs),process=False),np.vstack(C)
def shot(m,C,az,el,z=None,H=1000,pad=20,ctr=None,W=None,bg=.93):
    a,e=np.radians(az),np.radians(el); d=-np.array([np.sin(a)*np.cos(e),-np.cos(a)*np.cos(e),np.sin(e)]); r=np.cross(d,[0,0,1]);r/=np.linalg.norm(r);u=np.cross(r,d)
    p=m.vertices; 
    if z: p=p[(p[:,2]>=z[0])&(p[:,2]<=z[1])]
    a0,a1=(p@r).min()-pad,(p@r).max()+pad;b0,b1=(p@u).min()-pad,(p@u).max()+pad; s=(b1-b0)/H; w=int((a1-a0)/s)
    X,Y=np.meshgrid(a0+(np.arange(w)+.5)*s,b1-(np.arange(H)+.5)*s); o=X[...,None]*r+Y[...,None]*u-d*4000
    o=o.reshape(-1,3); ri=R(m); t=ri.intersects_first(o,np.tile(d,(len(o),1))); im=np.full((len(o),3),bg); h=t>=0
    n=m.face_normals[t[h]]; n*=-np.sign((n@d))[:,None]; L1=np.array(-d*.6+r*-.5+u*.7);L1/=np.linalg.norm(L1)
    sh=.32+.55*np.clip(n@L1,0,1)+.22*np.abs(n@d); im[h]=np.clip((C[t[h]]**(1/2.2))*sh[:,None]*1.05,0,1)
    return Image.fromarray((im.reshape(H,w,3)*255).astype(np.uint8))
if __name__=='__main__':
    a=sys.argv; kw=dict(x.split('=') for x in a[2:] if '=' in x); m,C=scene(kw.get('hide','').split(',') if 'hide' in kw else (),kw['only'].split(',') if 'only' in kw else ())
    if 'wires' in kw:
        from wires_mesh import load,tube_mesh
        V,F,K=[m.vertices],[m.faces],[C]; n=len(m.vertices)
        for w in load():
            if kw['wires']!='1' and not w['name'].startswith(tuple(kw['wires'].split(','))) and w['group'] not in kw['wires'].split(','): continue
            v,f,_=tube_mesh(np.array(w['pts']),w['od']/2); V.append(v);F.append(f+n);n+=len(v);K.append(np.tile(w['color'],(len(f),1)))
        m=trimesh.Trimesh(np.vstack(V),np.vstack(F),process=False); C=np.vstack(K)
    z=tuple(map(float,kw['z'].split(','))) if 'z' in kw else None
    if z: k=m.triangles_center[:,2]; q=(k>z[0]-5)&(k<z[1]+5); C=C[q]; m=trimesh.Trimesh(m.vertices,m.faces[q],process=False); m.remove_unreferenced_vertices()
    ims=[shot(m,C,*map(float,x.split('/')),H=int(kw.get('H',1000))) for x in kw.get('v','0/0,90/0').split(',')]
    W=sum(i.width for i in ims); o=Image.new('RGB',(W,ims[0].height)); x=0
    for i in ims: o.paste(i,(x,0)); x+=i.width
    o.save(a[1]); print(o.size)
