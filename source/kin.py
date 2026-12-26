"""Kinematic tree of the humanoid (mm, deg). name:(parent,origin,axis,lo,hi). +X = robot left, -Y front."""
import numpy as np, json
from lib import HIP,KNEE,ANK,WAIST,SH,ELB,WRP,WRR
J={}; X,Y,Z=(1,0,0),(0,1,0),(0,0,1)
J['torso']=('pelvis',(0,30,1098),Z,-60,60)
J['neck_yaw']=('torso',(0,4,1400),Z,-70,70); J['head']=('neck_yaw',(0,0,1438),X,-20,25)
for s,n in((1,'L'),(-1,'R')):
    o=lambda p:(s*p[0],p[1],p[2])
    a=lambda lo,hi:(lo,hi) if s>0 else (-hi,-lo)                 # mirrored joints about Y / Z
    J['hip_yaw_'+n]=('pelvis',o(HIP),Z,*a(-30,25)); J['hip_roll_'+n]=('hip_yaw_'+n,o(HIP),Y,*a(-35,4)); J['thigh_'+n]=('hip_roll_'+n,o(HIP),X,-100,22)
    J['shin_'+n]=('thigh_'+n,o(KNEE),X,0,105); J['ankle_'+n]=('shin_'+n,o(ANK),X,-45,25); J['foot_'+n]=('ankle_'+n,o(ANK),Y,*a(-15,15))
    J['sh_pitch_'+n]=('torso',o(SH),X,-170,45); J['sh_roll_'+n]=('sh_pitch_'+n,o(SH),Y,*a(-140,0)); J['uarm_'+n]=('sh_roll_'+n,o(SH),Z,*a(-90,90)); J['farm_'+n]=('uarm_'+n,o(ELB),X,-110,0)
    J['wroll_'+n]=('farm_'+n,o(ELB),Z,-90,90); J['wpitch_'+n]=('wroll_'+n,o(WRP),X,-40,40); J['hand_'+n]=('wpitch_'+n,o(WRR),Y,*a(-45,45))
LABEL={'torso':'Kamar yaw','neck_yaw':'Gardan yaw','head':'Gardan pitch','hip_yaw':'Hip yaw','hip_roll':'Hip roll','thigh':'Hip pitch','shin':'Ghutna','ankle':'Takhna pitch','foot':'Takhna roll','sh_pitch':'Kandha pitch','sh_roll':'Kandha roll','uarm':'Kandha yaw','farm':'Kohni','wroll':'Kalai roll','wpitch':'Kalai pitch','hand':'Kalai yaw'}
def rot(ax,deg,o=(0,0,0)):
    a=np.radians(deg); k=np.array(ax,float); K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]]); T=np.eye(4); R=np.eye(3)+np.sin(a)*K+(1-np.cos(a))*K@K; o=np.array(o,float); T[:3,:3]=R; T[:3,3]=o-R@o; return T
M={'A':((36.,374.),1),'B':((36.,314.),-1)}; HX=HIP[0]; XC={'A':HX+55.7,'B':HX-57.6}; XF={'A':HX+33.,'B':HX-33.}; CR=36.; BP=(72.,62.)   # crank centres (y,z), rod x at the crank and at the foot, crank radius, rod end on the foot (y,z)
def ankle_ik(p,r,s=1):
    """crank angles (deg about +X) and rod transforms in the shin frame for ankle pitch p, roll r"""
    out={}
    T=rot(X,p,(s*HX,30,80))@rot(Y,r,(s*HX,30,80))
    for k in 'AB':
        (cy,cz),_=M[k]; x=s*XC[k]; b0=np.array([s*XF[k],*BP]); a0=np.array([x,cy+CR,cz]); L=np.linalg.norm(a0-b0); b=(T@np.r_[b0,1])[:3]
        # a(t)=(x,cy+CR cos t, cz+CR sin t), |a-b|=L
        dy,dz=b[1]-cy,b[2]-cz; dx=x-b[0]; C=(CR*CR+dy*dy+dz*dz+dx*dx-L*L)/(2*CR); q=np.hypot(dy,dz); c=C/q
        if abs(c)>1: return None
        ph=np.arctan2(dz,dy); t=min((ph+np.arccos(c),ph-np.arccos(c)),key=lambda v:abs((v+np.pi)%(2*np.pi)-np.pi)); t=(t+np.pi)%(2*np.pi)-np.pi
        a=np.array([x,cy+CR*np.cos(t),cz+CR*np.sin(t)]); u0=(b0-a0)/L; u=(b-a)/L; v=np.cross(u0,u); w=u0@u; K=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]]); R=np.eye(3)+K+K@K/(1+w); Tr=np.eye(4); Tr[:3,:3]=R; Tr[:3,3]=a-R@a0
        out[k]=(np.degrees(t),rot(X,np.degrees(t),(0,cy,cz)),Tr)
    return out
def fk(q,root=None):
    T={'pelvis':np.eye(4) if root is None else root}
    for n,(p,o,ax,lo,hi) in J.items(): T[n]=T[p]@rot(ax,q.get(n,0.),o)
    for s,n in((1,'L'),(-1,'R')):
        T['pelvis0_'+n]=T['pelvis']; T['torso_'+n]=T['torso']; a=ankle_ik(q.get('ankle_'+n,0),q.get('foot_'+n,0),s)
        for k in 'AB':
            T['crank'+k+'_'+n]=T['shin_'+n]@(a[k][1] if a else np.eye(4)); T['rod'+k+'_'+n]=T['shin_'+n]@(a[k][2] if a else np.eye(4))
    return T
if __name__=='__main__':
    json.dump({n:list(v[:3])+[v[3],v[4]] for n,v in J.items()},open('/tmp/body/kin.json','w'))
    for p in(-45,-30,-15,0,15,25):
        for r in(-15,0,15):
            a=ankle_ik(p,r); print(p,r,None if a is None else {k:round(v[0],1) for k,v in a.items()})
