"""Power + heat budget of the whole robot (lumped estimates). -> /tmp/body/thermal.json"""
import json, io, contextlib, numpy as np
S=json.load(open('/tmp/body/sim.json')); T={}
# ---- head V3: no servos, no computer; display + cameras + audio, one quiet 40 mm fan (NF-A4x10 5V PWM curve from its data sheet) ----
from scipy.optimize import brentq
HL=[('Display 5.5 inch AMOLED (zyada tar kaala)',1,1.3,1.8,3.3),('Wide USB camera',2,.3,.8,1.2),('Gemini 335 depth camera',1,1.2,2.8,6.0),('XVF3800 mic board',1,.9,.9,1.2),('Speaker 36 mm (amp ke saath)',1,.1,1.0,3.5),('Pi Zero 2 W (chehra banata hai)',1,.7,1.5,3.0),('USB3 hub, IMU',1,.4,.6,.9),('Ear light rings',2,.1,.25,.5),('40 mm fan',1,.1,.25,.3)]
HP={k:sum(l[1]*l[i] for l in HL) for k,i in(('idle',2),('typ',3),('heavy',4))}; T['head']={k:dict(input=v/.9,load=v) for k,v in HP.items()}; T['head_L']=HL
fq=np.array([0,1.9,4.3,6.5,8.2])/3600; fp=np.array([1.78,1.32,.71,.51,0])*9.81; Aout=6*.0034*.033*.95; Ainh=(7*.0032*.024+5*.0034*.024+6*.0034*.02)*.9
Qh=brentq(lambda q:np.interp(q,fq,fp)-.5*1.12*q*q*(2.6/Aout**2+2.6/Ainh**2+3/.0011**2),1e-6,fq[-1]*.999); UAh=.13*.8/(1/7+.0022/.2+1/9); T['head_Q']=Qh*3600; T['head_T']={}
for k in HP:
    for Ta in(25,35,45):
        P=HP[k]/.9; mc=1.12*1007*Qh*(.6 if k=='idle' else 1); T['head_T'][f'{k}_{Ta}']=dict(Tair=Ta+P/(mc+UAh),Tnofan=Ta+P/(UAh+.05),Tskin=Ta+P/(mc+UAh)*UAh/(.104*9))
print('head fan m3/h %.1f'%(Qh*3600),'UA %.2f'%UAh,{k:{a:round(b,1) for a,b in v.items()} for k,v in T['head_T'].items()})
# ---- body electronics (W): idle, normal, max ----
E=[('Jetson T4000 (AI, chalna, dekhna)',1,15,45,90),('Motion controller (3x STM32H723) + CAN',1,2.5,3.5,5),('Ethernet switch',1,1.5,2.0,2.5),('Wi-Fi 6E / 5G board',1,1.5,4.0,9),('Pelvis IMU, BMS, foot boards (2)',1,.8,1.0,1.2),('BrainCo Revo 2 haath',2,2.8,5.0,25),('Haath ka camera (USB)',2,.3,1.0,1.5),('Body fans 80 mm (2)',2,.6,2.4,2.6)]
el={k:sum(e[1]*e[i] for e in E) for k,i in(('idle',2),('normal',3),('max',4))}; hd={'idle':T['head']['idle']['input'],'normal':T['head']['typ']['input'],'max':T['head']['heavy']['input']}
loss={k:(el[k]+hd[k])/.95-(el[k]+hd[k]) for k in el}; T['E']=E; T['el']=el; T['hd']=hd; T['loss']=loss
print('electronics',{k:round(v,1) for k,v in el.items()},'head',{k:round(v,1) for k,v in hd.items()},'dcdc loss',{k:round(v,1) for k,v in loss.items()})
aux={k:el[k]+hd[k]+loss[k] for k in el}; USE=52*18*.90; T['aux']=aux; T['Wh']=52*18; T['Wh_use']=USE
# ---- scenarios : motor power from inverse dynamics ----
sc={}
for n,m,a in(('Khada (stand)','stand','normal'),('0.5 m/s chalna','walk_0.5','normal'),('0.7 m/s chalna','walk_0.7','normal'),('Lagataar squat (3 s cycle)','squat','normal'),('1 kg dono haath mein, kohni 90°','carry_1kg','normal'),('3 kg dono haath mein, kohni 90°','carry_3kg','normal')):
    P=S[m]['P']*1.02+aux[a]; bat=(P/46.8)**2*13*.015/4; tot=P+bat; sc[n]=dict(motor=S[m]['P'],aux=aux[a],total=tot,heat=S[m]['heat']+aux[a]+bat,hours=USE/tot,I=tot/46.8,peak=S[m]['Ppk']+aux[a]); print(n,{k:round(v,2) for k,v in sc[n].items()})
T['sc']=sc
# ---- chest duct : fan curve against duct losses, old and new geometry with the same formulas (airflow.py) ----
import airflow as AF
for k in('normal','max'):
    agx=E[0][3 if k=='normal' else 4]; q=el[k]+loss[k]-sum(2*E[a][3 if k=='normal' else 4] for a in(5,6))
    for nw in('v3','new'):
        T[('duct_' if nw=='v3' else 'ductold_')+k]={Ta:{a:(b if isinstance(b,dict) else float(b)) for a,b in dict(AF.temps(nw,q,agx,Ta),q=q).items()} for Ta in(25,35,45)}; t=T[('duct_' if nw=='v3' else 'ductold_')+k]; print('duct',nw,k,round(q,1),{Ta:[round(v[a],1) for a in('CFM','frac','air','agx')] for Ta,v in t.items()})
    for nw in('v3','new'): T['fan1_%s_%s'%(nw,k)]={Ta:float(AF.temps(nw,q,agx,Ta,1)['agx']) for Ta in(25,35,45)}; T['fan0_%s_%s'%(nw,k)]={Ta:float(AF.natural(nw,q,agx,Ta)['agx']) for Ta in(25,35,45)}
    print('one fan',{n:round(T['fan1_%s_%s'%(n,k)][45],1) for n in('v3','new')},'no fan 25/35/45',{n:[round(v) for v in T['fan0_%s_%s'%(n,k)].values()] for n in('v3','new')})
T['fan1']=T['fan1_v3_normal'][45]
# ---- covers on the knee / hip pitch motors: lost surface against added aluminium cover area ----
h_open=11.5; h_gap=5.1; A_cov=.0061+.0113+.004; UA0=1/.70; A_fin=.0098*2; UA=UA0-A_cov*(h_open-h_gap)+A_fin*h_open*.72; T['cover_dT']=dict(plastic=UA0/(UA0-A_cov*(h_open-h_gap)),alu=UA0/UA); print('motor dT factor with covers',{a:round(b,3) for a,b in T['cover_dT'].items()})
# ---- motors ----
nm={'hip_yaw':'Hip yaw','hip_roll':'Hip roll','thigh':'Hip pitch','shin':'Ghutna','ankle_A':'Takhna A','ankle_B':'Takhna B','torso':'Kamar','sh_pitch':'Kandha pitch','sh_roll':'Kandha roll','uarm':'Kandha yaw','farm':'Kohni','wroll':'Kalai roll','wpitch':'Kalai pitch','hand':'Kalai yaw','neck_yaw':'Gardan yaw','head':'Gardan pitch'}
T['mot']={v:{s:S[s]['joint'][k]['dT'] for s in S if isinstance(S[s],dict) and 'joint' in S[s]}|{'pk_'+s:S[s]['joint'][k]['peak'] for s in('walk_0.5','walk_0.7','squat')} for k,v in nm.items()}
for v,r in T['mot'].items(): print(v,{a:round(b) for a,b in r.items()})
# ---- cables: voltage drop + heat ----
W=json.load(open('/tmp/body/wires_body.json')); R={'8 AWG':2.2,'12 AWG':5.75,'14 AWG':9.15,'16 AWG':14.6}; 
f=lambda pre,I:sum(R[w['spec'][:6].strip()]*w['L']/1e6*1.15 for w in W if w['name'].startswith(pre) and w['sig'] in('48V+','0V'))*np.array([I,I*I])
for pre,I in(('Left leg A',8),('Left leg B',8),('Left arm',4),('Battery',9)): d=f(pre,I); print(pre,I,'A drop %.2f V, %.1f W'%tuple(d)); T.setdefault('cab',{})[pre]=[I,*d.tolist()]
json.dump(T,open('/tmp/body/thermal.json','w'),indent=1)
