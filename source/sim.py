"""MuJoCo mass/inertia model + inverse dynamics (prescribed motion, no balance controller). -> /tmp/body/sim.json"""
import numpy as np, json, mujoco, trimesh
from kin import J, fk, ankle_ik, rot
from scipy.spatial.transform import Rotation as Ro
reg=[r for r in json.load(open('/tmp/body/reg.json')) if r['group']!='wire']; W=json.load(open('/tmp/body/wires_body.json'))+json.load(open('/tmp/body/wires_head.json'))
GPM={'6-core':38,'RS04G':(34*2.5*.97,120*2.5*.97,2.1*2.5*.97,.16,1.9),'8 AWG':100,'12 AWG':42,'14 AWG':27,'16 AWG':18,'18 AWG':11.5,'20 AWG':7.6,'24 AWG twis':22,'4-core: 2x22':36,'4-core: 2x18':52,'Cat6A':42,'USB 3.2':30,'4-core 26':15,'2-core':8,'RG178':8,'4-core 28':10,'3-core':10,'micro':8,'USB 2':14,'4-core 30':6,'5-core':7,'32 AWG':3}
def wmass(w): 
    g=next((v for k,v in GPM.items() if w['spec'].startswith(k)),12); return (g*w['L']/1000*1.15+ (9 if w['od']>4 else 4 if w['od']>2.5 else 1.5))
mp={'pelvis0_L':'pelvis','pelvis0_R':'pelvis','torso_L':'torso','torso_R':'torso'}
for s in 'LR':
    for k in('crankA','crankB','rodA','rodB'): mp[f'{k}_{s}']='shin_'+s
links=['pelvis']+list(J); M={l:[] for l in links}
for r in reg:
    d=np.load('/tmp/body/m/'+r['name']+'.npz'); m=trimesh.Trimesh(d['v'],d['f'],process=False); l=mp.get(r['link'],r['link']); kg=r['mass']/1000
    if kg<=0: continue
    try: v=m.volume; c=m.center_mass if v>1 else m.bounds.mean(0); I=m.moment_inertia/v*kg if v>1 else np.eye(3)
    except Exception: v=0
    if v<=1 or np.any(c<m.bounds[0]) or np.any(c>m.bounds[1]) or np.linalg.eigvalsh(I).min()<=0: e=m.extents; c=m.bounds.mean(0); I=np.diag([e[1]**2+e[2]**2,e[0]**2+e[2]**2,e[0]**2+e[1]**2])*kg/12
    M[l].append((kg,c,I))
ww=sum(wmass(w) for w in W)/1000
for w in W:
    p=np.array(w['pts']); kg=wmass(w)/1000
    for a,l in((p[:len(p)//2],w['la']),(p[len(p)//2:],w['lb'])): M[mp.get(l,l)].append((kg/2,a.mean(0),np.diag([1.,1.,1.])*kg*50))
FAST=1.1; tot0=sum(x[0] for l in M.values() for x in l)
for l in M:
    k=sum(x[0] for x in M[l]); 
    if k: c=sum(x[0]*x[1] for x in M[l])/k; M[l].append((FAST*k/tot0,c,np.eye(3)*FAST*k/tot0*400))
def lump(L):
    k=sum(x[0] for x in L); c=sum(x[0]*x[1] for x in L)/k; I=sum(x[2]+x[0]*((x[1]-c)@(x[1]-c)*np.eye(3)-np.outer(x[1]-c,x[1]-c)) for x in L); return k,c,I
LM={l:lump(M[l]) for l in links}; TOT=sum(v[0] for v in LM.values()); COM=sum(v[0]*v[1] for v in LM.values())/TOT
ch={l:[n for n in J if J[n][0]==l] for l in links}
def body(l,po,ind=2):
    o=np.array(J[l][1],float) if l in J else np.zeros(3); k,c,I=LM[l]; p=(o-po)/1000; c=(c-o)/1000; I=(I+I.T)/2e6; s=' '*ind
    x=f'{s}<body name="{l}" pos="{p[0]:.6g} {p[1]:.6g} {p[2]:.6g}">\n{s} <inertial mass="{k:.6g}" pos="{c[0]:.6g} {c[1]:.6g} {c[2]:.6g}" fullinertia="{I[0,0]:.6g} {I[1,1]:.6g} {I[2,2]:.6g} {I[0,1]:.6g} {I[0,2]:.6g} {I[1,2]:.6g}"/>\n'
    if l=='pelvis': x+=f'{s} <freejoint name="root"/>\n'
    else: a=J[l][2]; x+=f'{s} <joint name="{l}" type="hinge" axis="{a[0]} {a[1]} {a[2]}" range="{J[l][3]} {J[l][4]}" armature="{.2 if l.startswith(('hip_roll','thigh','shin')) else .02}"/>\n'
    if l.startswith('foot'): sx=J['hip_yaw_L'][1][0]*(1 if l[-1]=='L' else -1); x+=f'{s} <geom type="box" size=".047 .128 .005" pos="0 {(-17-30)/1000:.4f} {(5-80)/1000:.4f}"/>\n'
    for c_ in ch[l]: x+=body(c_,o,ind+1)
    return x+f'{s}</body>\n'
XML='<mujoco model="humanoid_v3">\n <compiler angle="degree" balanceinertia="true"/>\n <option gravity="0 0 -9.81" timestep="0.002"/>\n <worldbody>\n  <geom name="floor" type="plane" size="5 5 .1"/>\n  <light pos="0 -2 3"/>\n'+body('pelvis',np.zeros(3))+' </worldbody>\n</mujoco>\n'
open('/tmp/body/humanoid_v3_mujoco.xml','w').write(XML)
m=mujoco.MjModel.from_xml_string(XML); d=mujoco.MjData(m); m.opt.disableflags|=mujoco.mjtDisableBit.mjDSBL_CONTACT|mujoco.mjtDisableBit.mjDSBL_LIMIT
JA={n:m.jnt_dofadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in J}; QA={n:m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in J}
def leg_ik(dv):
    """hip->ankle vector (mm, pelvis frame) -> hip roll, hip pitch, knee, ankle pitch, ankle roll (deg); foot flat"""
    x,y,z=dv; L=np.linalg.norm(dv); kn=np.arccos(np.clip((2*395**2-L*L)/(2*395**2),-1,1)); kn=np.pi-kn
    ro=np.arctan2(-x,-z); b=np.hypot(x,z)                    # Ry(ro)*(0,y,-b)=dv
    # in the sagittal plane: rotate X by hip: thigh+shin. vector angle from down toward +y
    al=np.arctan2(y,b); hp=al-kn/2; return np.degrees([ro,hp,kn,-(hp+kn),-ro])
def qset(root,q):
    v=np.zeros(m.nq); v[:3]=root; v[3]=1
    for n,a in q.items(): v[QA[n]]=np.radians(a)
    return v
def feet_split(tau,qpos,qv,qa,wL,ext=()):
    """floor reaction = weighted least-norm foot wrenches (centre of sole) that balance the root residual exactly"""
    o=qpos[:3]; F=tau[:3]; T=tau[3:6]; f=np.zeros(m.nv); A=[]; Wi=[]; JJ=[]
    for n,s in(('foot_L',wL),('foot_R',1-wL)):
        s=max(s,1e-6); b=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,n); sx=J['hip_yaw_L'][1][0]/1000*(1 if n[-1]=='L' else -1); p=d.xpos[b]+d.xmat[b].reshape(3,3)@np.array([0,(FC-30)/1000,-.08]); r=p-o
        S=np.array([[0,-r[2],r[1]],[r[2],0,-r[0]],[-r[1],r[0],0]]); A.append(np.block([[np.eye(3),np.zeros((3,3))],[S,np.eye(3)]])); Wi+=[s*1,s*1,s*1,s*.0016,s*.0036,s*.0016]
        jp,jr=np.zeros((3,m.nv)),np.zeros((3,m.nv)); mujoco.mj_jac(m,d,jp,jr,p,b); JJ.append(np.vstack([jp,jr]))
    A=np.hstack(A); Wi=np.array(Wi); w=Wi*(A.T@np.linalg.solve((A*Wi)@A.T,np.r_[F,T]))
    return tau-JJ[0].T@w[:6]-JJ[1].T@w[6:]
def run(traj,dt,wfun,ext=None):
    Q=np.array([qset(*t) for t in traj]); n=len(Q); V=np.zeros((n,m.nv)); A=np.zeros((n,m.nv))
    for i in range(n): a,b=max(i-1,0),min(i+1,n-1); mujoco.mj_differentiatePos(m,V[i],(b-a)*dt,Q[a],Q[b])
    A=np.gradient(V,dt,axis=0); TA=[]; Z=[]
    for i in range(n):
        d.qpos[:]=Q[i]; d.qvel[:]=V[i]; d.qacc[:]=A[i]; d.xfrc_applied[:]=0
        mujoco.mj_inverse(m,d); t=d.qfrc_inverse.copy()
        if ext: 
            for bn,p,F in ext(i): b=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,bn); jp=np.zeros((3,m.nv)); mujoco.mj_jac(m,d,jp,None,d.xpos[b]+np.array(p),b); t-=jp.T@np.array(F)
        o=Q[i][:3]; Fz=t[2]; Mx,My=t[3],t[4]; z=o[2]; Z.append((o[0]-(My+z*t[0]*1)/Fz if 0 else o[0]-(My+0*t[0])/Fz-t[0]/Fz*z, o[1]+(Mx)/Fz-t[1]/Fz*z)); TA.append(feet_split(t,Q[i],V[i],A[i],wfun(i)))
    return Q,V,np.array(TA),np.array(Z)
HX_=J['hip_yaw_L'][1][0]
KEYS=['hip_yaw','hip_roll','thigh','shin','ankle_A','ankle_B','torso','sh_pitch','sh_roll','uarm','farm','wroll','wpitch','hand','neck_yaw','head']
MOT={'hip_yaw':'RS03','hip_roll':'RS04G','thigh':'RS04G','shin':'RS04G','ankle_A':'10P','ankle_B':'10P','torso':'10P','sh_pitch':'RS03','sh_roll':'10P','uarm':'10P','farm':'10P','wroll':'RS00','wpitch':'RS00','hand':'RS05','neck_yaw':'RS05','head':'RS00'}
#        cont Nm in our mounting, peak, kt, Rline, standby W
PM={'RS04G':(34*2.5*.97,120*2.5*.97,2.1*2.5*.97,.16,1.9),'RS04':(34,120,2.1,.16,1.9),'RS03':(20,60,2.36,.39,1.9),'RS06':(11,36,1.09,.163,.9),'RS00':(5,14,1.48,.70,.9),'RS05':(1.8,5.5,.94,1.45,.9),'10P':(9.5,42,3.73,1.41,.9)}
def motors(Q,V,T):
    """joint torque/speed -> motor torque/speed incl. ankle parallel linkage"""
    o={}
    for n in J:
        if n.startswith(('ankle','foot')): continue
        o[n]=(T[:,JA[n]],V[:,JA[n]])
    for s,sg in(('L',1),('R',-1)):
        p,r=Q[:,QA['ankle_'+s]],Q[:,QA['foot_'+s]]; tp,tr=T[:,JA['ankle_'+s]],T[:,JA['foot_'+s]]; vp,vr=V[:,JA['ankle_'+s]],V[:,JA['foot_'+s]]; ta,tb,va,vb=[],[],[],[]
        for i in range(len(p)):
            f=lambda a,b:np.array([ankle_ik(np.degrees(a),np.degrees(b),sg)[k][0] for k in 'AB'])*np.pi/180; h=1e-3; Jc=np.stack([(f(p[i]+h,r[i])-f(p[i]-h,r[i]))/(2*h),(f(p[i],r[i]+h)-f(p[i],r[i]-h))/(2*h)],1)
            t=np.linalg.solve(Jc.T,[tp[i],tr[i]]); w=Jc@[vp[i],vr[i]]; ta.append(t[0]);tb.append(t[1]);va.append(w[0]);vb.append(w[1])
        o['ankle_A_'+s]=(np.array(ta),np.array(va)); o['ankle_B_'+s]=(np.array(tb),np.array(vb))
    return o
def stats(o,stall=False):
    R={}; P=0; H=0
    for n,(t,w) in o.items():
        k=n[:-2] if n[-2:] in('_L','_R') else n; c,pk,kt,rl,sb=PM[MOT[k]]; cu=1.5*rl*(t/kt)**2; me=t*w; el=cu+sb+np.where(me>0,me/.95,me*.6); P=P+el; H=H+cu+sb+np.where(me>0,me*.05,-me*.4)
        cc=c*(28.5/40 if stall and MOT[k]!='10P' else 1); r=dict(peak=float(np.abs(t).max()),rms=float(np.sqrt((t**2).mean())),wmax=float(np.abs(w).max()*9.549),cu=float(cu.mean())); r['use']=r['rms']/cc; r['pk']=r['peak']/pk; r['dT']=95*r['use']**2
        if k not in R or r['rms']>R[k]['rms']: R[k]=r
    return dict(joint=R,P=float(np.mean(P)),Ppk=float(np.max(P)),heat=float(np.mean(H)))
Hh=870.; res=dict(total=TOT,com=COM.tolist(),links={l:LM[l][0] for l in links},wire_kg=ww,fast=FAST)
ARM=dict(sh_roll_L=-8,sh_roll_R=8,farm_L=-20,farm_R=-20)
def both(dvL,dvR): 
    q={}
    for s,dv in(('L',dvL),('R',dvR)):
        a=leg_ik(np.array(dv)); q.update({'hip_roll_'+s:a[0],'thigh_'+s:a[1],'shin_'+s:a[2],'ankle_'+s:a[3],'foot_'+s:a[4]})
    return q
FC=15.                                                    # ZMP reference inside the sole (sole spans y=-145..111, ankle at 30)
def pose_static(h,arm=ARM,ext=None,lean=None,wL=.5,dx=0):
    """find pelvis fore-aft shift so that ZMP is at foot centre"""
    y=0.
    for _ in range(12):
        q=both((dx*0-dx,-y,-(h-80)),(-dx,-y,-(h-80))); q.update(arm); 
        if lean: q['thigh_L']-=0
        r=[(np.array([dx,y,h-Hh])/1000,q)]*3; Q,V,T,Z=run(r,.01,lambda i:wL,ext); e=Z[1][1]*1000-FC; y-=e*.8
    return Q,V,T,Z,y
def report(n,s,note=''):
    print('==',n,note,'P %.0f W peak %.0f heat %.0f'%(s['P'],s['Ppk'],s['heat'])); 
    for k in KEYS:
        r=s['joint'][k]
        if r['use']>.12 or r['pk']>.25: print('  %-9s %s rms %5.1f pk %5.1f rpm %4.0f use %.2f pk%% %.2f dT %.0f'%(k,MOT[k],r['rms'],r['peak'],r['wmax'],r['use'],r['pk'],r['dT']))
if __name__=='__main__':
    print('mass',round(TOT,2),'wire',round(ww,2),'CoM',COM.round(1),{k:round(v[0],2) for k,v in LM.items()})
    Q,V,T,Z,y=pose_static(860); s=stats(motors(Q,V,T),True); res['stand']=s; report('stand h860',s,'pelvis y %.0f zmp %s'%(y,(Z[1]*1000).round(0)))
    Q,V,T,Z,y=pose_static(560); s=stats(motors(Q,V,T),True); res['squat_hold']=s; report('squat hold h560',s,'pelvis y %.0f'%y)
    # single leg stand, knee slightly bent
    Q,V,T,Z,y=pose_static(850,wL=1.,dx=82.); s=stats(motors(Q,V,T),True); res['one_leg']=s; report('one leg',s,str((Z[1]*1000).round(0)))
    # squat cycle 3 s
    dt=.02; tt=np.arange(0,3+dt,dt); yy=np.interp(np.linspace(560,860,7),np.linspace(560,860,7),[pose_static(h)[4] for h in np.linspace(560,860,7)]); hs=710+150*np.cos(2*np.pi*tt/3)
    tr=[(np.array([0,np.interp(h,np.linspace(560,860,7),yy),h-Hh])/1000,{**both((0,-np.interp(h,np.linspace(560,860,7),yy),-(h-80)),(0,-np.interp(h,np.linspace(560,860,7),yy),-(h-80))),**ARM}) for h in hs]
    Q,V,T,Z=run(tr,dt,lambda i:.5); s=stats(motors(Q,V,T)); res['squat']=s; report('squat cycle',s,'zmp y %.0f..%.0f'%(Z[:,1].min()*1000,Z[:,1].max()*1000)); np.savez('/tmp/body/tr_squat.npz',Q=Q)
    # walking: ZMP reference -> CoM by solving c - (zc/g) c'' = zmp (periodic), corrected with the full multibody ZMP
    def walk(step,Ts,h=800.,lift=50.,ds=.3,speedname=''):
        dt=.01; N=int(round(Ts/dt)); n=2*N; T2=2*Ts; v=step/Ts; t=np.arange(n)*dt; zc=(COM[2]-(Hh-h)); al=zc/9810./dt**2
        def zref(tm):                                      # returns zmp x, zmp y - (-v t)
            k=int(tm//Ts); u=(tm/Ts)-k; st=1 if k%2==0 else -1; a=np.clip(u/(ds/2)*.5+.5,0,1)*1.; b=np.clip((1-u)/(ds/2)*.5+.5,0,1); a=a*a*(3-2*a); b=b*b*(3-2*b)
            x=st*82.*(a if u<.5 else b); x=st*82.*(2*(a if u<.5 else b)-1); y=-k*step+(step*(1-a) if u<.5 else -step*(1-b)); return x,y+v*tm
        zr=np.array([zref(x) for x in t]); M_=np.eye(n)*(1+2*al)-al*(np.roll(np.eye(n),1,0)+np.roll(np.eye(n),-1,0)); inv=np.linalg.inv(M_); c=inv@zr; yoff=pose_static(h)[4]; WLf=lambda tm:0
        def traj(c):
            tr=[];WL=[]
            for i in range(-N//2,n+N//2):
                tm=i*dt; ii=i%n; k=int(np.floor(tm/Ts+1e-9)); u=tm/Ts-k; st=1 if k%2==0 else -1; p=np.array([c[ii,0],c[ii,1]-v*tm+yoff,h-Hh]); y0=-k*step
                r=np.clip((u-ds/2)/(1-ds),0,1); sw=r**3*(10-15*r+6*r*r); fy=y0+step-2*step*sw; fz=lift*(64*(r*(1-r))**3)
                hip=lambda s:p+np.array([s*HX_,30,870.]); dv={st:np.array([st*HX_,y0+30,80.])-hip(st),-st:np.array([-st*HX_,fy+30,80+fz])-hip(-st)}; q=both(dv[1],dv[-1]); ph=np.pi*tm/Ts+np.pi/2; q.update(dict(sh_roll_L=-8,sh_roll_R=8,sh_pitch_L=16*np.sin(ph),sh_pitch_R=-16*np.sin(ph),farm_L=-25,farm_R=-25)); tr.append((p/1000,q))
                a=(np.clip(u/(ds/2)*.5+.5,0,1) if u<.5 else np.clip((1-u)/(ds/2)*.5+.5,0,1)); a=a*a*(3-2*a); WL.append(a if st>0 else 1-a)
            return tr,WL
        for it in range(5):
            tr,WL=traj(c); Q,V,T,Z=run(tr,dt,lambda i:WL[i]); g=slice(N//2,N//2+n); zz=Z[g]*1000; tgt=np.stack([zr[:,0],zr[:,1]-v*t+FC],1); e=tgt-zz; 
            if it<4: c=c+.8*(inv@e)
        s=stats({k:(a[g],b[g]) for k,(a,b) in motors(Q,V,T).items()}); s['zmp_err']=[float(np.abs(e[:,0]).max()),float(np.abs(e[:,1]).max())]; np.savez('/tmp/body/tr_walk_%d.npz'%round(step/Ts),Q=Q[g],T=np.array([motors(Q,V,T)['shin_L'][0][g],motors(Q,V,T)['thigh_L'][0][g],motors(Q,V,T)['hip_roll_L'][0][g]])); return s
    for st,Ts,n in((300,.6,'walk_0.5'),(350,.5,'walk_0.7')): s=walk(st,Ts); s['v']=st/Ts/1000; res[n]=s; report(n,s,'%.2f m/s zmp err %s'%(s['v'],np.round(s['zmp_err'])))
    # arms: 3 kg in each hand, elbow 90 deg; and arm fully forward
    g=9.81
    for n,pl,a in(('carry_3kg',3.,dict(farm_L=-90,farm_R=-90)),('carry_1kg',1.,dict(farm_L=-90,farm_R=-90)),('reach_0kg',0.,dict(sh_pitch_L=-85,sh_pitch_R=-85,farm_L=-5,farm_R=-5)),('reach_2kg',2.,dict(sh_pitch_L=-85,sh_pitch_R=-85,farm_L=-5,farm_R=-5))):
        a={**dict(sh_roll_L=-8,sh_roll_R=8),**a}; ex=lambda i:[('hand_L',(0,0,0),(0,0,-pl*g)),('hand_R',(0,0,0),(0,0,-pl*g))]
        Q,V,T,Z,y=pose_static(860,a,ex); s=stats(motors(Q,V,T),True); res[n]=s; report(n,s)
    json.dump(res,open('/tmp/body/sim.json','w'),indent=1)
