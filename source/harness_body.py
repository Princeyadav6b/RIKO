from router import *; from lib import *; from kin import J; import time, sys
SOFT=()
reg=json.load(open('/tmp/body/reg.json')); parts=[r['name'] for r in reg if r['group']!='wire' and not r['name'].startswith(('plug_',)+SOFT)]
HX=HIP[0]; AX=SH[0]; PORT=lambda s:(s*137,78,1447); CHAN=lambda s,k:[(s*(AX+(-12,-6,1,9.5)[k]),67.6,z) for z in(1346,1328,1312)]+[(s*(AX+(-9,-4,2,8)[k]),y,z) for y,z in((66,1285),(65,1235),(68,1196),(67.4,1162),(71.4,1128))]
WCH=lambda s,k:[(s*(AX+(-10,-4,2,9)[k]),y,z) for y,z in((69,1070),(68.4,1050),(68,1034),(61,1005),(61,965))]
HOLE=lambda s:[(s*92,-22,1103),(s*62,-6,1080),(s*46,12,1050),(s*41,14,1032)]; WAIST=lambda x:[(92,-22,1103),(62,-6,1080),(47,30,1062),(31+x*.4,63,1048),(x,70,1034)]
LV={'hip_yaw':lambda s,k:[(s*(46+k*5),80,985),(s*(66+k*5.5),89,954),(s*(HX+(-5,5,0)[k]),148,(935,935,940)[k])],'hip_roll':lambda s,k:[(s*(HX+(-10,10,-9)[k]),148,(936,936,941)[k]),(s*53,92,926),(s*52,90,895)]}
MT=json.load(open('/tmp/body/mates.json')); MP={}
for n_,m_ in MT.items(): MP['waist' if n_=='waist_yaw' else n_+('_L' if m_['mirror'] else '')]=(m_['k'],m_['o'],m_['z'],m_['x'],'pelvis' if m_['hlink'].startswith('pelvis') else m_['hlink']+('_L' if m_['mirror'] and m_['hlink']!='torso' else ''))
def mir(p): return (-p[0],p[1],p[2])
def pin(n,w):
    """w: P (48V+), N (0V), C (CAN)"""
    b=n[:-2]+'_L' if n.endswith('_R') else n; k,o,z,x,l=MP[b]; rr,T=MOTOR[k][5],MOTOR[k][6]; pl=cq.Plane(origin=o,normal=z,xDir=x)
    y={'P':-3.5,'N':2.5,'C':10}[w]; p=pl.toWorldCoords((rr+.5,y,-T+3.)).toTuple(); d=pl.xDir.toTuple()
    if n.endswith('_R'): p,d=mir(p),mir(d); l=l[:-2]+'_R' if l.endswith('_L') else l
    return (p,d),l
COLR={'48V+':(.55,.015,.012),'0V':(.012,.012,.014),'24V+':(.75,.22,.02),'12V+':(.80,.45,.02),'5V+':(.70,.12,.30),'CAN':(.80,.62,.02),'ETH':(.02,.12,.60),'USB':(.30,.32,.36),'SIG':(.03,.36,.10),'COAX':(.62,.62,.58),'48V charge':(.55,.015,.012),'MIPI':(.35,.05,.50),'SERVO':(.45,.18,.05),'AUDIO':(.05,.42,.45),'HDMI':(.35,.05,.50)}
SP={'8AWG':(6.6,'8 AWG silicone'),'12AWG':(4.5,'12 AWG silicone'),'14AWG':(3.5,'14 AWG silicone'),'16AWG':(3.0,'16 AWG silicone'),'18AWG':(2.3,'18 AWG silicone'),'20AWG':(1.8,'20 AWG silicone'),'CAN':(4.2,'24 AWG twisted pair, shielded'),'HYB':(5.2,'4-core: 2x22 AWG + CAN pair, shielded'),'HAND':(6.0,'4-core: 2x18 AWG + CAN pair, shielded'),'ETH':(5.0,'Cat6A flex, 26 AWG, shielded'),'USB3':(4.6,'USB 3.2 Gen1 shielded'),'SIG':(3.2,'4-core 26 AWG shielded'),'SIG2':(2.4,'2-core 24 AWG'),'COAX':(1.8,'RG178 coax'),'LC':(2.6,'4-core 28 AWG shielded'),'USB2':(2.8,'USB 2.0 shielded'),'HC':(4.2,'6-core: USB 2.0 + RS485 pair, shielded')}
W_=[]                               # name, a(pin,link), b, signal, spec, group, via, slack
def wire(name,a,b,sig,spec,grp,via=(),mm=None): W_.append((name,a,b,sig,spec,grp,via))
P=lambda x,y,z,d=None,l='torso':(((x,y,z),d),l)
UP,DN,FR,BK,LF,RT=(0,0,1),(0,0,-1),(0,-1,0),(0,1,0),(1,0,0),(-1,0,0)
# ---- torso power ----
wire('Battery + to contactor',P(100,43,1266,FR),P(-66,-43,1166,FR),'48V+','8AWG','Battery'); wire('Battery - to PDB',P(100,43,1282,FR),P(73,-6,1144,FR),'0V','8AWG','Battery')
wire('Charge port +',P(100,100,1338,FR),P(-50,-43,1150,FR),'48V+','12AWG','Battery'); wire('Charge port -',P(100,100,1326,FR),P(73,-6,1120,FR),'0V','12AWG','Battery')
wire('PDB to DC-DC 48V+',P(44,-14,1177,UP),P(41,-19,1200,FR),'48V+','14AWG','DC-DC'); wire('PDB to DC-DC 0V',P(33,-14,1177,UP),P(28,-19,1200,FR),'0V','14AWG','DC-DC')
wire('Brake resistor +',P(-51,20,1113,RT),P(-46,-43,1124,FR),'48V+','14AWG','DC-DC',[(-100,14,1121),(-100,-5,1121)]); wire('Brake resistor -',P(51,20,1113,LF),P(13,-36,1130,FR),'0V','14AWG','DC-DC',[(100,14,1121),(100,-5,1121)])
wire('Jetson T4000 12V+',P(27,-15.4,1238,FR),P(-80,-27,1202,FR),'12V+','16AWG','DC-DC'); wire('Jetson T4000 0V',P(34,-15.4,1238,FR),P(-74,-27,1208,FR),'0V','16AWG','DC-DC')
wire('Motion board 12V+',P(79,-19,1200,FR),P(60,-54,1200,FR),'12V+','20AWG','DC-DC'); wire('Motion board 0V',P(67,-19,1200,FR),P(66,-54,1200,FR),'0V','20AWG','DC-DC')
wire('Switch + WiFi board 12V+',P(78,-9,1293.6,UP),P(-10,-26.6,1322,FR),'12V+','20AWG','DC-DC'); wire('Switch + WiFi board 0V',P(82,-9,1293.6,UP),P(-14,-26.6,1322,FR),'0V','20AWG','DC-DC')
for i,x in((1,-66),(2,66)): wire('Body fan %d (12V, PWM, tacho)'%i,P(x-10,4.6,1334,FR),P(76-i*6,-9,1293.6,UP),'SIG','SIG','DC-DC')
# ---- limbs: 48 V chain and CAN chain ----
PD=lambda i:P(-13.2+i*10.4,-20.3,1165,FR); PN=lambda i:P(-13.2+i*10.4,-20.3,1154.5,FR)
CB=lambda i:P(-77.5+i*19.5,-57,1282.6,UP)
for s,n,ia,ib,ic,ca,cb,cc in((1,'L',7,6,8,7,6,8),(-1,'R',1,2,0,1,2,0)):
    S='Left' if s>0 else 'Right'; hole=HOLE(s); g=S+' leg'
    ch=['hip_yaw','hip_roll','hip_pitch']
    for w,sig,sp,st in(('P','48V+','12AWG',PD(ia)),('N','0V','12AWG',PN(ia)),('C','CAN','CAN',CB(ca))):
        wire(f'{S} leg A {sig}: chest to hip yaw',st,pin('hip_yaw_'+n,w),sig,sp,g,hole)
        for a,b in zip(ch,ch[1:]): wire(f'{S} leg A {sig}: {a} to {b}'.replace('_',' '),pin(f'{a}_{n}',w),pin(f'{b}_{n}',w),sig,sp,g,LV[a](s,'PNC'.index(w)))
    ch=['knee','ankle_A','ankle_B']
    for w,sig,sp,st in(('P','48V+','12AWG',PD(ib)),('N','0V','12AWG',PN(ib)),('C','CAN','HYB',CB(cb))):
        wire(f'{S} leg B {sig}: chest to knee',st,pin('knee_'+n,w),sig,sp,g,hole)
        for a,b in zip(ch,ch[1:]): wire(f'{S} leg B {sig}: {a} to {b}'.replace('_',' '),pin(f'{a}_{n}',w),pin(f'{b}_{n}',w),sig,sp if w=='C' else '16AWG',g)
    fb=P(s*HX,-11.5,58.6,UP,'foot_'+n); wire(f'{S} leg B CAN+12V: ankle B to foot board',pin('ankle_B_'+n,'C'),fb,'CAN','HYB',g,[(s*HX,14,215),(s*HX,12,150),(s*HX,6,112)])
    for i,(x,y) in enumerate(((-27,-106),(27,-106),(-27,76),(27,76))): wire(f'{S} foot load cell {i+1}',P(s*(HX+x*.6),y,24,((-1 if x>0 else 1)*s,0,0),'foot_'+n),P(s*(HX+(-10+i*6)),-17,44,FR,'foot_'+n),'SIG','LC',g)
    g=S+' arm'; ch=['sh_pitch','sh_roll','sh_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw']; up_=[(s*98,-18,1240),(s*97,-18,1307)]
    VI=lambda a,k:[PORT(s)] if a=='sh_pitch' else CHAN(s,k) if a=='sh_yaw' else WCH(s,k)[:1] if a=='elbow' else WCH(s,k)[1:] if a=='wrist_roll' else []
    for w,sig,sp,st in(('P','48V+','14AWG',PD(ic)),('N','0V','14AWG',PN(ic)),('C','CAN','CAN',CB(cc))):
        k='PNC'.index(w); wire(f'{S} arm {sig}: chest to shoulder pitch',st,pin('sh_pitch_'+n,w),sig,sp,g,up_)
        for a,b in zip(ch,ch[1:]): wire(f'{S} arm {sig}: {a} to {b}'.replace('_',' ').replace('sh ','shoulder '),pin(f'{a}_{n}',w),pin(f'{b}_{n}',w),sig,'16AWG' if sp=='14AWG' and a in('elbow','wrist_roll','wrist_pitch') else sp,g,VI(a,k))
    q_=[]
    for m in ch[:6]: a0,d0=pin(f'{m}_{n}','C')[0]; q_+=([tuple(np.array(a0)+np.array(d0)*9)] if m=='sh_roll' else [])+VI(m,3)
    wire(f'{S} hand camera USB: hand plug to camera',P(s*(AX+15.4),20,821.8,(s,0,0),'hand_'+n),P(s*(AX+9.6),-1,825,(s,0,0),'hand_'+n),'USB','SIG2',g)
    wire(f'{S} hand RS485 + camera USB: chest to hand',P(s*30,-54,1204,FR),P(s*(AX+15.4),45,821.8,(s,0,0),'hand_'+n),'SIG','HC',g,up_+[(s*127,33,1333),(s*134.4,41,1347),(s*134.6,60,1353),(s*134.4,71,1374)]+q_+[(s*(AX+4),71,908),(s*(AX+12),66,870)])
    for w,sig,y in(('P','48V+',36),('N','0V',28)): wire(f'{S} hand {sig}: wrist yaw to hand',pin('wrist_yaw_'+n,w),P(s*(AX+15.4),y,821.8,(s,0,0),'hand_'+n),sig,'18AWG',g,[(s*(AX+23.5),57,855)] if w=='N' else ())
# ---- waist + neck ----
wire('Waist yaw 48V+',P(-34,-31,1172,FR),pin('waist','P'),'48V+','16AWG','Waist + neck',WAIST(-7)); wire('Waist yaw 0V',PN(4),pin('waist','N'),'0V','16AWG','Waist + neck',WAIST(0)); wire('Waist yaw CAN',CB(4),pin('waist','C'),'CAN','CAN','Waist + neck',WAIST(7))
wire('Neck 48V+: chest to neck yaw',PD(3),pin('neck_yaw','P'),'48V+','16AWG','Waist + neck'); wire('Neck 0V: chest to neck yaw',PN(3),pin('neck_yaw','N'),'0V','16AWG','Waist + neck'); wire('Neck CAN: chest to neck yaw',CB(3),pin('neck_yaw','C'),'CAN','CAN','Waist + neck')
for w,sig,sp in(('P','48V+','16AWG'),('N','0V','16AWG'),('C','CAN','CAN')): wire(f'Neck {sig}: neck yaw to neck pitch',pin('neck_yaw',w),pin('neck_pitch',w),sig,sp,'Waist + neck',[(-12 if w=='P' else 12 if w=='N' else -18,64,1396)])
HB=1471.
wire('Head 24V+',P(58,-9,1293.6,UP),P(-10,24,HB,DN,'head'),'24V+','16AWG','Head trunk',[(-6,64,1396)]); wire('Head 0V',P(53,-9,1293.6,UP),P(0,24,HB,DN,'head'),'0V','16AWG','Head trunk',[(0,64,1396)]); wire('Head USB3',P(-13,-23,1198,FR),P(10,24,HB,DN,'head'),'USB','USB3','Head trunk',[(6,64,1396)])
# ---- data ----
wire('Jetson T4000 to switch, Ethernet',P(-57,-25,1199,FR),P(-50,-9.5,1328,BK),'ETH','ETH','Data'); wire('Switch to motion board, Ethernet',P(-38,-9.5,1328,BK),P(-74,-57,1195.4,DN),'ETH','ETH','Data')
wire('Hand cameras: motion board USB hub to Jetson',P(-52,-57,1195.4,DN),P(-46,-25,1199,FR),'USB','USB2','Data'); wire('WiFi / 5G board to Jetson, USB3',P(30,-26.8,1340,FR),P(-35,-25,1199,FR),'USB','USB3','Data')
wire('Pelvis IMU',P(12,-54,1196,FR),P(0,73.6,1003,UP,'pelvis'),'SIG','SIG','Data',WAIST(14))
wire('BMS data',P(-20,-54,1196,FR),P(97,46,1250,FR),'SIG','SIG','Data')
wire('E-stop loop',P(-100,103,1346,FR),P(-70,-43,1132,FR),'SIG','SIG2','Data'); wire('Power switch',P(100,105,1360,FR),P(-26,-31,1164,FR),'SIG','SIG2','Data'); wire('Motor safe-off (STO) to motion board',P(-56,-43,1173,FR),P(-50,-54,1196,FR),'SIG','SIG2','Data')
wire('Chest light',P(12,-66,1379,BK),P(34,-54,1196,FR),'SIG','SIG2','Data')
for i,(x,z) in enumerate(((-108,1373),(108,1373))): wire('Antenna coax %d'%(i+1),P(x,105,z,DN),P(47+i*7,-26.8,1360,FR),'COAX','COAX','Data')
def hullset():
    """convex hulls of the closed shells (slightly shrunk): inside = hidden"""
    from scipy.spatial import ConvexHull
    G=[['v3_chest_front','v3_chest_back','v3_battery_door'],['v3_abdomen'],['v3_neck_sleeve','v3_head_collar'],['v3_pelvis_shell'],['v3_head_visor','v3_head_back']]
    for t in 'LR': G+=[[f'{n}_{t}' for n in g] for g in(['v3_thigh_front','v3_thigh_rear'],['v3_shin_front','v3_shin_rear'],['v3_foot_shell'],['v3_ankle_bellows'],['v3_upper_arm_front','v3_upper_arm_rear'],['v3_forearm_front','v3_forearm_rear'],['v3_wrist_roll_sleeve'],['v3_wrist_cuff'],['v3_shoulder_back'],['v3_shoulder_yaw_ring'],['v3_shoulder_collar'])]+[[('elbow',t)]]
    o=[]
    for g in G:
        if isinstance(g[0],tuple):                                                             # wedge between elbow housing and its cable guard
            v=np.load(f'/tmp/body/m/v3_elbow_guard_{g[0][1]}.npz')['v']; sx=1 if g[0][1]=='L' else -1; v=np.vstack([v,[[sx*(AX+q),SH[1],ELB[2]] for q in(-36,33)]])
        else: v=np.vstack([np.load('/tmp/body/m/'+n+'.npz')['v'] for n in g])
        h=ConvexHull(v[::max(1,len(v)//6000)]); o.append((np.unique(np.round(h.equations,3),axis=0),v.min(0),v.max(0)))
    return o
def region(x,y,z):
    X=np.array(np.meshgrid(x,y,z,indexing='ij'),np.float32); D=np.full(X.shape[1:],60.,np.float32)
    for eq,lo,hi in hullset():
        i=[slice(max(0,int(np.searchsorted(c,lo[k]-30))),int(np.searchsorted(c,hi[k]+30))) for k,c in enumerate((x,y,z))]; q=X[(slice(None),*i)]; d=np.full(q.shape[1:],-1e3,np.float32)
        for a,b,c,e in eq: np.maximum(d,a*q[0]+b*q[1]+c*q[2]+e,out=d)
        np.minimum(D[tuple(i)],d,out=D[tuple(i)])
    o=1+np.clip((D+2.5)/3,0,9); X_,Y,Z=np.abs(X[0]),X[1],X[2]
    air=(Z>1096)&(Z<1310)&(X_<150)&(Y>3); out=(D>25)&~((Z>780)&(Z<960)&(X_<160)); side=(X_>146)&(X_<158)&(Z>560)&(Z<1010); return np.where(air|side,40.,np.where(out,np.maximum(o,18.),o)).astype(np.float32)
if __name__=='__main__':
    t0=time.time(); G=Grid((-245,-92,12),(245,166,1482),2.8,parts,region); print('t',round(time.time()-t0,1)); out=[]; bad=0
    order=sorted(range(len(W_)),key=lambda i:(0 if W_[i][5]=='Waist + neck' else 1,-SP[W_[i][4]][0],'Right' in W_[i][0])); done={}
    for i in order:
        name,(a,la),(b,lb),sig,spec,grp,via=W_[i]; r=SP[spec][0]/2; tw=done.get(name.replace('Right','Left'))
        if name.startswith('Right') and 'chest' not in name and tw: q=(tw[0]*np.array([-1,1,1]),*tw[1:]); G.mark(q[0],r)
        else: q=G.route(a,b,r,via,clear=1.3 if name.endswith('foot load cell 2') or name.endswith('0V: hip roll to hip pitch') else 1.0 if 'leg A' in name and 'chest' not in name or name in('Jetson T4000 to switch, Ethernet','Right arm CAN: chest to shoulder pitch','Neck CAN: chest to neck yaw','Right arm 0V: chest to shoulder pitch','E-stop loop','Waist yaw 48V+','Waist yaw 0V') else .72)
        done[name]=q
        if q is None: print('FAIL',name); bad+=1; continue
        p,L,sn,sh=q; 
        if sn>14 or sh<1: print('note',name,'snap %.0f shrink %.1f'%(sn,sh))
        out.append(dict(id=i,name=name,sig=sig,spec=SP[spec][1],od=2*r,color=COLR[sig],group=grp,la=la,lb=lb,L=round(float(L)),pts=np.round(p,2).tolist()))
    out.sort(key=lambda w:w['id']); json.dump(out,open('/tmp/body/wires_body.json','w')); print(len(out),'wires, total m',round(sum(w['L'] for w in out)/1000,1),'failed',bad,'t',round(time.time()-t0,1))
