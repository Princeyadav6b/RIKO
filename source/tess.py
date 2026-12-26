import cadquery as cq, numpy as np, sys, json, os
from OCP.BRep import BRep_Builder; from OCP.BRepTools import BRepTools; from OCP.TopoDS import TopoDS_Shape
Q='/tmp/body/q/'; M='/tmp/body/m/'
def load(n):
    s=TopoDS_Shape(); BRepTools.Read_s(s,Q+n+'.brep',BRep_Builder()); return cq.Shape.cast(s)
if __name__=='__main__':
    reg=json.load(open('/tmp/body/reg.json')); pre=sys.argv[1:]; nt=0
    for r in reg:
        n=r['name']
        if r.get('mesh'): continue
        if pre and not any(n.startswith(p) for p in pre): continue
        if not pre and os.path.exists(M+n+'.npz') and os.path.getmtime(M+n+'.npz')>os.path.getmtime(Q+n+'.brep'): continue
        tol,an=(.09,.16) if r['group']=='cover' else (.05,.14) if r['group']=='skin' else (.18,.35)
        v,f=load(n).tessellate(tol,an); np.savez(M+n+'.npz',v=np.array([p.toTuple() for p in v],np.float32),f=np.array(f,np.int32)); nt+=len(f)
    print('tessellated tris',nt)
