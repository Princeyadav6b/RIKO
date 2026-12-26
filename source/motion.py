"""Self-collision sweep: each joint through its range, plus combined poses. Reports first new contact."""
import fcl, numpy as np, json
from kin import *
reg=[r for r in json.load(open('/tmp/body/reg.json')) if r['group']!='wire']
O=[]
for r in reg:
    d=np.load('/tmp/body/m/'+r['name']+'.npz'); v,f=d['v'].astype(float),d['f']
    if r['name'].startswith(('v3_neck_sleeve','v3_wrist_cuff','v3_ankle_bellows')): continue      # soft knit / silicone
    if len(f)==0 or r.get('head') and r['group'] not in('skin','frame'): continue
    b=fcl.BVHModel(); b.beginModel(len(v),len(f)); b.addSubModel(v,f); b.endModel(); O.append((r['name'],r['link'],fcl.CollisionObject(b,fcl.Transform())))
N=[n for n,_,_ in O]; LK=np.array([l for _,l,_ in O]); OB=[o for _,_,o in O]
CO=[]
for n in N:
    v=np.load('/tmp/body/m/'+n+'.npz')['v'].astype(float); lo,hi=v.min(0),v.max(0); CO.append([[(lo,hi)[i][0],(lo,hi)[j][1],(lo,hi)[k][2]] for i in(0,1) for j in(0,1) for k in(0,1)])
CO=np.array(CO); RIG={'pelvis0_L':'pelvis','pelvis0_R':'pelvis','torso_L':'torso','torso_R':'torso'}; LR=np.array([RIG.get(l,l) for l in LK])
rq,cache=fcl.CollisionRequest(),{}
def pairs(q,stop=None):
    T=fk(q); tr=np.array([T[l] for l in LK]); w=np.einsum('nij,nkj->nki',tr[:,:3,:3],CO)+tr[:,None,:3,3]; lo,hi=w.min(1),w.max(1)
    for o,t in zip(OB,tr): o.setTransform(fcl.Transform(t[:3,:3].copy(),t[:3,3].copy()))
    ov=np.all((lo[:,None]<hi[None])&(lo[None]<hi[:,None]),2)&(LR[:,None]!=LR[None]); hit=set()
    for a,b in zip(*np.nonzero(np.triu(ov))):
        k=(N[a],N[b])
        if stop is not None and k in stop: continue
        if fcl.collide(OB[a],OB[b],rq,fcl.CollisionResult()): hit.add(k)
    return hit
OPEN={'sh_roll_L':-18,'sh_roll_R':18}; base=pairs(OPEN); print('arms straight down:',[p for p in pairs({}) if 'hand' in p[0]+p[1] and p[0].endswith('_L')]); print('rest-pose touching pairs (pins/bearings):',len(base)); print('\n'.join('   '+' | '.join(p) for p in sorted(base) if not p[0].endswith('_R')))
for t in 'LR': base|={(f'ankle_rod_{k}_{t}',f'foot_frame_{t}') for k in 'AB'}|{(f'ankle_rod_{k}_{t}',f'ankle_pin_{k}_{t}') for k in 'AB'}|{(f'ankle_pin_{k}_{t}',f'ankle_rod_{k}_{t}') for k in 'AB'}|{(f'foot_frame_{t}',f'ankle_rod_{k}_{t}') for k in 'AB'}   # spherical rod end on its pin (free to 25 deg); assert len(base)>5,'collision engine not working'
T0={'shin_L':90}; assert pairs({'thigh_L':-170},base),'sanity: impossible pose must collide'
res={}
for n,(p,o,ax,lo,hi) in J.items():
    if n.endswith('_R') or n=='jaw': continue
    for sgn,end in((-1,lo),(1,hi)):
        if end==0: continue
        st=min(5,abs(end)/2); lim=end; why=''
        for a in np.arange(st,abs(end)+.1,st):
            new=pairs({'sh_roll_L':-18,'sh_roll_R':18,n:sgn*a},base)
            if new: lim=sgn*(a-st); why=list(new)[:3]; break
        res[f'{n}{"-" if sgn<0 else "+"}']=(end,float(lim)); print(n,'target',end,'free to',lim,why)
json.dump(res,open('/tmp/body/motion.json','w'))
P={'squat':dict(sh_roll_L=-18,sh_roll_R=18,thigh_L=-75,shin_L=105,ankle_L=-35,thigh_R=-75,shin_R=105,ankle_R=-35,sh_pitch_L=-60,sh_pitch_R=-60,farm_L=-30,farm_R=-30),
'step':dict(sh_roll_L=-15,sh_roll_R=15,thigh_L=-30,shin_L=40,ankle_L=-10,thigh_R=15,shin_R=15,ankle_R=-20,sh_pitch_L=20,sh_pitch_R=-25,farm_L=-30,farm_R=-40),
'wave':dict(sh_roll_L=-18,sh_roll_R=82,uarm_R=-86,farm_R=-96),'wave_in':dict(sh_roll_L=-18,sh_roll_R=82,uarm_R=-86,farm_R=-108),'wave_out':dict(sh_roll_L=-18,sh_roll_R=82,uarm_R=-86,farm_R=-80),'reach':dict(sh_pitch_L=-90,sh_pitch_R=-90,farm_L=-10,farm_R=-10,torso=20,neck_yaw=40,head=15)}
for k,q in P.items(): print(k,list(pairs(q,base))[:8])
