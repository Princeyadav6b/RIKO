"""Wiring + screws + parts workbook -> Humanoid_V3_wiring_and_parts.xlsx"""
import json, re, collections; from openpyxl import Workbook; from openpyxl.styles import Font,PatternFill,Alignment,Border,Side; from openpyxl.utils import get_column_letter as L
B='/tmp/body/'; W=json.load(open(B+'wires_body.json'))+json.load(open(B+'wires_head.json')); FX={f['id']:f for f in json.load(open(B+'wflex.json'))}; SC=json.load(open(B+'screws.json')); R=json.load(open(B+'reg.json'))
wb=Workbook(); INK='1C2326'; HF=PatternFill('solid',fgColor='E4E7E6'); INP=Font(name='Arial',size=10,color='0000FF'); F=Font(name='Arial',size=10); FB=Font(name='Arial',size=10,bold=True); th=Side(style='thin',color='C9CED0')
def sheet(n,title,note,head,rows,w,first=False,start=4):
    s=wb.active if first else wb.create_sheet(); s.title=n; s['A1']=title; s['A1'].font=Font(name='Arial',size=14,bold=True,color=INK); s['A2']=note; s['A2'].font=Font(name='Arial',size=10,color='58646A'); s.sheet_view.showGridLines=False
    for j,h in enumerate(head): c=s.cell(start,j+1,h); c.font=FB; c.fill=HF; c.alignment=Alignment(wrap_text=True,vertical='center'); c.border=Border(bottom=th)
    for i,r in enumerate(rows):
        for j,v in enumerate(r): c=s.cell(start+1+i,j+1,v); c.font=F; c.border=Border(bottom=th); c.alignment=Alignment(vertical='top',wrap_text=isinstance(v,str) and not v.startswith('=') and len(v)>18)
    for j,x in enumerate(w): s.column_dimensions[L(j+1)].width=x
    s.row_dimensions[start].height=32; s.freeze_panes=s.cell(start+1,3 if n=='Wires' else 1); s.page_setup.orientation='landscape'; s.page_setup.fitToWidth=1; s.page_setup.fitToHeight=0; s.sheet_properties.pageSetUpPr.fitToPage=True; return s
SG={'48V+':'48 V +','0V':'0 V','24V+':'24 V +','12V+':'12 V +','5V+':'5 V +','CAN':'CAN bus','ETH':'Ethernet','USB':'USB','MIPI':'MIPI camera','SERVO':'Servo 5 V + data','AUDIO':'Speaker','HDMI':'HDMI','SIG':'Signal','COAX':'Antenna'}
CN=lambda c:(lambda h:h)( '%02X%02X%02X'%tuple(int(min(1,x*1.25+.004)**.4545*255) for x in c))
def jn(w): return ', '.join(k.replace('_',' ') for k in FX[w['id']].get('worst',{}) or {}) if FX[w['id']]['slack']>1 else ''
rows=[['W%03d'%w['id'],w['name'],w['group'],SG[w['sig']],w['spec'],w['od'],w['L'],round(FX[w['id']]['slack']) if FX[w['id']]['slack']>1 else 0,f"=ROUNDUP((G{i+7}+H{i+7}+$H$4)*(1+$H$3),-1)",jn(w)] for i,w in enumerate(W)]
s=sheet('Wires','Humanoid V3: har wire ki list','Route length CAD se hai. Extra = joint poora ghoomne par kitna zyada chahiye. Neele numbers aap badal sakte hain.',['Wire','Kahan se kahan','Hissa','Signal','Cable','OD mm','Route mm','Joint extra mm','Kaatne ki lambai mm','Kaun se joint kheenchte hain'],rows,[8,52,14,16,38,8,10,11,13,40],True,6)
s['G3']='Extra margin'; s['H3']=.05; s['H3'].number_format='0%'; s['G4']='Dono sire, mm'; s['H4']=60
for c in('H3','H4'): s[c].font=INP
for c in('G3','G4'): s[c].font=F
for i,w in enumerate(W): s.cell(7+i,1).fill=PatternFill('solid',fgColor=CN(w['color'])); s.cell(7+i,1).font=Font(name='Arial',size=10,bold=True,color='FFFFFF' if sum(w['color'])<1.0 else INK)
N=6+len(W); s.auto_filter.ref=f'A6:J{N}'
sp=sorted({w['spec'] for w in W}); rows=[[c,f"=COUNTIF(Wires!$E$7:$E${N},A{i+5})",f"=SUMIF(Wires!$E$7:$E${N},A{i+5},Wires!$I$7:$I${N})/1000",f"=ROUNDUP(C{i+5}*1.15,0)"] for i,c in enumerate(sp)]
s=sheet('Cable kharid','Cable kitni kharidni hai','15 % wastage joda hai. 2-core se zyada wali cable ki lambai poori cable ki hai, har core ki nahi.',['Cable','Kitne tukde','Kul metre','Kharidne ke metre'],rows,[46,13,12,18]); 
for i in range(len(sp)+1): s.cell(5+i,3).number_format='0.0'
e=5+len(sp); s.cell(e,1,'Kul').font=FB; s.cell(e,2,f'=SUM(B5:B{e-1})').font=FB; s.cell(e,3,f'=SUM(C5:C{e-1})').font=FB
PW=[('Main','Battery se 48 V board','AS150 connector, contactor',60,'8 AWG'),('F0','Right arm','Kandha se kalai tak 7 motors + Revo 2 haath (48 V)',15,'14 AWG, kohni ke baad 16 AWG'),('F1','Right leg A','Hip yaw, hip roll, hip pitch',25,'12 AWG'),('F2','Right leg B','Ghutna, takhna A, takhna B',25,'12 AWG, ghutne ke baad 16 AWG'),('F3','Neck','Gardan yaw, gardan pitch',5,'16 AWG'),('F4','Waist','Kamar yaw',10,'16 AWG'),('F5','DC-DC board','24 V sir, 12 V Jetson + boards + fans, 5 V',10,'14 AWG'),('F6','Left leg B','Ghutna, takhna A, takhna B',25,'12 AWG, ghutne ke baad 16 AWG'),('F7','Left leg A','Hip yaw, hip roll, hip pitch',25,'12 AWG'),('F8','Left arm','Kandha se kalai tak 7 motors + Revo 2 haath (48 V)',15,'14 AWG, kohni ke baad 16 AWG')]
AMP={'8 AWG':'70 (anumaan)','12 AWG':31,'14 AWG':20,'16 AWG':13}
sheet('Power','48 V power branches','Fuse values shuruaati sujhaav hain. Asli motor current naap kar pakka karein. 0 V har branch ke saath waapas 48 V board par aata hai.',['Fuse','Branch','Kya chalta hai','Fuse A (DC 60 V+)','Cable','Cable limit A'],[[a,b,c,d,e,AMP[e[:6].strip()]] for a,b,c,d,e in PW],[8,26,38,14,30,16])
LEG='hip_yaw hip_roll hip_pitch knee ankle_A ankle_B'.split(); ARM='sh_pitch sh_roll sh_yaw elbow wrist_roll wrist_pitch wrist_yaw'.split(); HN=dict(hip_yaw='Hip yaw',hip_roll='Hip roll',hip_pitch='Hip pitch',knee='Ghutna',ankle_A='Takhna A',ankle_B='Takhna B',sh_pitch='Kandha pitch',sh_roll='Kandha roll',sh_yaw='Kandha yaw',elbow='Kohni',wrist_roll='Kalai roll',wrist_pitch='Kalai pitch',wrist_yaw='Kalai yaw',waist_yaw='Kamar yaw',neck_yaw='Gardan yaw',neck_pitch='Gardan pitch')
TY={k:v['k'] for k,v in json.load(open(B+'mates.json')).items()}; BUS=[(0,'Right arm',[a+'|R' for a in ARM]),(1,'Right leg A',[a+'|R' for a in LEG[:3]]),(2,'Right leg B',[a+'|R' for a in LEG[3:]]+['Right foot board']),(3,'Neck',['neck_yaw','neck_pitch']),(4,'Waist',['waist_yaw']),(6,'Left leg B',[a+'|L' for a in LEG[3:]]+['Left foot board']),(7,'Left leg A',[a+'|L' for a in LEG[:3]]),(8,'Left arm',[a+'|L' for a in ARM])]
rows=[]
for b,n,ds in BUS:
    for i,d in enumerate(ds): k=d.split('|')[0]; rows.append([b,n,i+1,(('Left ' if d.endswith('|L') else 'Right ' if d.endswith('|R') else '')+HN[k]) if k in HN else d,'RobStride '+TY[k] if k in TY else 'STM32 board',('120 ohm' if i==len(ds)-1 else '')])
rows+=[[5,'Khaali (spare)','','','',''],['RS485-1','Right hand',126,'BrainCo Revo 2, right','6 motors, 11 joints','120 ohm'],['RS485-2','Left hand',127,'BrainCo Revo 2, left','6 motors, 11 joints','120 ohm']]
sheet('CAN','CAN bus map','CAN 2.0, 1 Mbps. Node ID sujhaav hain, haath ke ID BrainCo ke software se badal sakte hain. 120 ohm motion board par bhi lagta hai. Dono haath RS485 par hain.',['Bus','Kahan','Node ID','Device','Type','Aakhri sire par'],rows,[7,16,10,26,18,16])
nm=lambda p:p.replace('_L','').replace('_',' '); SD={'output':'Output flange','front':'Aage ka mount','rear':'Peeche ka mount'}; rows=[]
for q in SC:
    k=q['motor']; part=', '.join(nm(p) for p in q['parts'])
    if not part and q['type']=='RS04': part={'output':'gear sun','front':'gear ring'}.get(q['side'],'')
    if part: rows.append([HN[k],q['type'],SD[q['side']],part,q['n'],q['size'],q['pcd'],2 if q['both'] else 1])
rows+= [['Hip roll, hip pitch, ghutna','Gear output','Output plate','hip roll bracket, thigh plate outer, shin plate outer',12,'M4',109,6],['Hip roll, hip pitch, ghutna','Gear output','6 mm hardened pin','hip roll bracket, thigh plate outer, shin plate outer',6,'pin 6',75,6],['Thigh','Carbon plates','Ghutna clamp','thigh plates (dono taraf)',8,'M5','',2],['Thigh','Carbon plates','Spacer, 4 tube, countersunk','thigh plate outer + inner',8,'M5','',2],['Shin','Carbon plates','Spacer, 3 tube, countersunk','shin plate outer + inner',6,'M5','',2],['Chhaati','Plates','Side plate se base rail','chest side plate, chest base rails',6,'M4','',2],['Chhaati','Plates','Side plate se mid plate','chest side plate, chest mid plate',4,'M3','',2],['Chhaati','Plates','Top frame ke pair','chest mid plate, chest top frame',4,'M4','',2],['Chhaati','Plates','Body fans','chest mid plate, fan',4,'M4','',2],['Paon','Load cell','Upar aur neeche','foot frame, foot sole plate',8,'M6','',2]]
rows=[r+[f'=E{i+5}*H{i+5}'] for i,r in enumerate(rows)]
s=sheet('Screws','Kaun sa screw kahan','Motor ke hole patterns RobStride ki STEP files se liye hain. Screw ki lambai part ki motai + 1.5 x diameter rakhein, motor ke andar datasheet ki limit se zyada na jaye.',['Joint','Motor / hissa','Kahan','Kis part mein','Ek jagah kitne','Size','Circle diameter mm','Kitni jagah','Kul'],rows,[24,14,20,44,10,10,12,10,8]); e=5+len(rows); s.cell(e,1,'Kul').font=FB; s.cell(e,9,f'=SUM(I5:I{e-1})').font=FB
MM={'RS04':(1420,'120 / 40',255),'RS03':(900,'60 / 20',225),'10P':(460,'42 / 9.5 khade hue',199),'RS00':(310,'14 / 5',125),'RS05':(191,'5.5 / 1.8',110)}; cnt=collections.Counter(); wh=collections.defaultdict(list)
for k,v in json.load(open(B+'mates.json')).items(): cnt[v['k']]+=2 if v['mirror'] else 1; wh[v['k']].append(HN[k])
rows=[['Joint motor','RobStride '+k,cnt[k],MM[k][1]+' N.m peak / lagataar, 48 V, CAN. '+', '.join(wh[k]),MM[k][0],MM[k][2]] for k in('RS04','RS03','10P','RS00','RS05')]; assert sum(cnt.values())==29
gm=lambda p:round(sum(r['mass'] for r in R if r['name'].startswith(p)))
g6=sum(r['mass'] for r in R if r['group']=='gear')/6
rows+=[['Haath','BrainCo Revo 2 Pro (left + right)',2,'6 motor, 11 joint, 50 N grip, 48 V aur RS485. Basic model 48 V nahi leta. Daam: ek European shop, 5,600 EUR bina tax',383,6500],
['Gear','2.5:1 planetary set (khud banana hai)',6,'Sun 48T, 6 planet 12T, ring 72T, module 1.25, 9.8 mm chaudi',round(g6),None],
['Battery','Molicel INR21700-P50B cell',52,'13S4P, 46.8 V, 20 Ah, 936 Wh',70,None],['Battery','BMS 13S, 60 A+, CAN/UART',1,'Smart BMS',gm('battery_bms'),None],
['Computer','NVIDIA Jetson T4000 64GB module',1,'1,200 FP4 TFLOPS, 40 se 70 W. Developer kit nahi aata. Daam 1,000 module par NVIDIA ka hai, ek module mehnga hoga',330,2999],['Computer','Carrier board for T4000 (699 pin)',1,'USB3, Ethernet, NVMe',gm('jetson_carrier'),None],['Computer','Raspberry Pi Zero 2 W (sir)',1,'Chehre ki screen banata hai',11,None],
['Control','Motion board: 3 x STM32H723',1,'9 CAN bus + 2 RS485 + USB hub, custom PCB',gm('motion_controller'),None],['Power','DC-DC board 48 V se 24 / 12 / 5 V',1,'12 V par 10 A se zyada: Jetson akela 90 W tak ja sakta hai',gm('dcdc_board'),None],['Power','48 V board: contactor + 10 fuses',1,'Custom',gm('power_distribution'),None],['Power','Brake resistor 100 W',1,'Motor se wapas aayi bijli ke liye',gm('brake_resistor'),None],
['Chehra','Waveshare 5.5 inch HDMI AMOLED',1,'1080 x 1920, 5 V. CAD mein sirf khula panel hai: kharidne se pehle outline naapein, shops alag size likhte hain',24,122],['Sensor','Orbbec Gemini 335 (sir)',1,'Depth camera, 0.26 se 3 m, USB3',97,None],['Sensor','Wide USB camera 120 deg (sir)',2,'Aankhon ki jagah, chehre ke dono taraf',gm('head_wide_camera_L')+gm('head_wide_camera_lens_L'),None],['Sensor','USB camera 120 deg (kalai)',2,'Haath kya pakad raha hai',gm('hand_camera_120deg_L'),None],['Sensor','XVF3800 mic array',1,'4 mics, awaaz ki disha, USB',gm('head_mic_array'),None],['Sensor','IMU BNO086 (sir)',1,'I2C',gm('head_imu'),None],['Sensor','IMU (pelvis)',1,'Balance ke liye',gm('imu_pelvis'),None],['Sensor','Load cell (paon)',8,'4 har paon mein',None,None],['Awaaz','Speaker 36 mm, 4 ohm',1,'',38,None],
['Cooling','Delta AFB0812HH 80 mm fan',2,'12 V, 37.4 CFM. Chhaati mein, PWM se dheere chalte hain',130,None],['Cooling','Noctua NF-A4x10 5V PWM fan',1,'Sir mein, 19.6 dB(A) tak',15,None],['Cooling','Aluminium drum + heat pad',4,'Hip pitch aur ghutne ke motor par',None,None],['Network','Ethernet switch 5 port',1,'',gm('ethernet_switch'),None],['Network','Wi-Fi 6E / 5G board',1,'',gm('wifi'),None],['Wiring','Braided sleeve PET, kaali, 10 se 16 mm (metre)',8,'Kandha, kohni, hip aur ghutne ki cables ke upar',None,None],['Safety','Emergency stop',1,'Contactor kholta hai',gm('estop'),None]]
rows=[r+[f'=IF(E{i+5}="","",C{i+5}*E{i+5}/1000)',f'=IF(F{i+5}="","",C{i+5}*F{i+5})'] for i,r in enumerate(rows)]
s=sheet('Kharidne ke parts','Mukhya bought parts','Daam: 2026 mein shop ya company ke page par dekhe gaye, tax aur shipping ke bina. Khaali daam = maine check nahi kiya. Revo 2 ka USD daam EUR se lagbhag badla hai. Neele numbers badal sakte hain.',['Kism','Part','Kitne','Kaam / data','Weight g (ek)','Daam USD (ek)','Kul kg','Kul USD'],rows,[14,38,8,62,12,13,10,12])
for i in range(len(rows)):
    s.cell(5+i,7).number_format='0.00'; s.cell(5+i,8).number_format='#,##0'; s.cell(5+i,6).number_format='#,##0'; s.cell(5+i,6).font=INP
e=5+len(rows); s.cell(e,1,'Kul (jinka daam ya weight likha hai)').font=FB
for c,q in((7,'G'),(8,'H')): s.cell(e,c,f'=SUM({q}5:{q}{e-1})').font=FB; s.cell(e,c).number_format='0.00' if c==7 else '#,##0'
# edge guards from the pose check
P=collections.defaultdict(lambda:[0,set()]); 
for ln in open('/var/tmp/v3/wflex.txt'):
    m=re.match(r'\s{4}(.+?) \[(.+)\]\s*$',ln)
    if m:
        for d,p in re.findall(r"\((-?[\d.]+), '([^']+)'\)",m[2]):
            k=re.sub(r'_[LR]$','',p); P[k][0]=max(P[k][0],-float(d)); P[k][1].add(re.sub(r'^(Left|Right) ','',m[1]).split(':')[0])
rows=[[k.replace('_',' '),round(v[0],1),', '.join(sorted(v[1]))] for k,v in sorted(P.items(),key=lambda x:-x[1][0])]
sheet('Edge guard','Yahan rubber grommet ya edge guard lagana hai','Squat, kadam, haath aage aur mudne ke pose mein wires in kinaron ko 1 mm se zyada dabaati hain (CAD estimate).',['Part','Kitna dabti hai mm','Kaun si wires'],rows,[34,16,80])
wb.save('/home/user/humanoid_v3/Humanoid_V3_wiring_and_parts.xlsx'); print('saved',wb.sheetnames,len(W))
