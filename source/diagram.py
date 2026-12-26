"""Wiring diagrams (power, data + CAN, head) -> Humanoid_V3_wiring_diagram.pdf + PNG previews in /tmp/body"""
import os; os.environ.setdefault('MPLCONFIGDIR','/tmp/mpl'); import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from matplotlib.patches import FancyBboxPatch,Circle; from matplotlib.backends.backend_pdf import PdfPages
plt.rcParams.update({'font.family':'Liberation Sans','pdf.fonttype':42}); INK='#1c2326'; MU='#58646a'; LN='#c9ced0'; C={'48':'#c62a1f','0':'#1c2326','24':'#d06a12','12':'#b58a00','5':'#b0306a','can':'#8a7a00','eth':'#1f5fc0','usb':'#5b6166','sig':'#2f8a3c','mipi':'#7a3bb0','srv':'#a4501f'}
def page(t,sub):
    f=plt.figure(figsize=(16.5,11.7)); a=f.add_axes([0,0,1,1]); a.set_xlim(0,420); a.set_ylim(0,297); a.axis('off'); a.text(14,282,t,fontsize=22,fontweight='bold',color=INK,va='center'); a.text(14,271,sub,fontsize=12.5,color=MU,va='center'); return f,a
def box(a,x,y,w,h,t,s='',fc='#f3f4f2',fs=12.5):
    a.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=1.6',fc=fc,ec=INK,lw=1.1,zorder=3)); n=s.count('\n')+1 if s else 0; tn=t.count('\n')+1; H=tn*5.2+n*4.5; y0=y+h/2+H/2
    a.text(x+w/2,y0-tn*2.6,t,fontsize=fs,fontweight='bold',color=INK,ha='center',va='center',zorder=4,linespacing=1.15)
    if s: a.text(x+w/2,y0-tn*5.2-n*2.25,s,fontsize=10.6,color=MU,ha='center',va='center',zorder=4,linespacing=1.2)
def wire(a,P,c,lw=2.2,t='',at=None,ha='center',ls='-',dy=2.6):
    a.plot(*zip(*P),color=C[c],lw=lw,solid_joinstyle='round',zorder=2,ls=ls)
    if t: x,y=at or ((P[0][0]+P[1][0])/2,(P[0][1]+P[1][1])/2); a.text(x,y+dy,t,fontsize=10.6,color=C[c],ha=ha,va='center',zorder=5)
def chips(a,x,y,L,c,w=27,g=4.5,h=11):
    for i,s in enumerate(L):
        if i: a.plot([x+i*(w+g)-g,x+i*(w+g)],[y,y],color=C[c],lw=2.2,zorder=2)
        a.add_patch(FancyBboxPatch((x+i*(w+g),y-h/2),w,h,boxstyle='round,pad=0,rounding_size=1.4',fc='white',ec=C[c],lw=1.1,zorder=3)); a.text(x+i*(w+g)+w/2,y,s,fontsize=9.8,color=INK,ha='center',va='center',zorder=4,linespacing=1.12)
ARM=['Kandha\npitch','Kandha\nroll','Kandha\nyaw','Kohni','Kalai\nroll','Kalai\npitch','Kalai\nyaw']; ARP=ARM+['Revo 2\nhaath']; LA=['Hip yaw','Hip roll','Hip pitch']; LB=['Ghutna','Takhna A','Takhna B']
ROW=[('F8','15 A','Left arm','14 AWG',ARP),('F0','15 A','Right arm','14 AWG',ARP),('F7','25 A','Left leg A','12 AWG',LA),('F6','25 A','Left leg B','12 AWG',LB),('F1','25 A','Right leg A','12 AWG',LA),('F2','25 A','Right leg B','12 AWG',LB),('F4','10 A','Waist','16 AWG',['Kamar yaw']),('F3','5 A','Neck','16 AWG',['Gardan\nyaw','Gardan\npitch'])]
def power():
    f,a=page('Humanoid V3: power wiring','48 V bus. Har line mein + aur 0 V dono wires hain. Fuse values shuruaati hain, asli current naap kar pakka karein.')
    box(a,14,196,46,30,'Battery','13S4P, 46.8 V\n20 Ah, 936 Wh'); box(a,14,150,46,24,'BMS 13S','Cell bachaav\nDC 60 A'); box(a,14,108,46,22,'Main fuse 60 A','DC 60 V+'); box(a,14,62,46,26,'Contactor','E-stop dabao to\nmotor power band')
    for y0,y1 in((196,174),(150,130),(108,88)): wire(a,[(37,y0),(37,y1)],'48',4)
    a.text(40,185,'8 AWG',fontsize=10.6,color=C['48'],va='center'); box(a,14,22,20,18,'E-stop','',fs=11.5); box(a,40,22,20,18,'Power\nswitch','',fs=11.5); wire(a,[(24,40),(24,62)],'sig',1.6); wire(a,[(50,40),(50,62)],'sig',1.6); box(a,72,213,38,16,'Charge port','54.6 V, 12 AWG',fs=11.5); wire(a,[(72,221),(60,221)],'48',2.4)
    a.add_patch(FancyBboxPatch((84,20),26,184,boxstyle='round,pad=0,rounding_size=1.6',fc='#f3f4f2',ec=INK,lw=1.1,zorder=3)); a.text(97,14,'48 V board',fontsize=12.5,fontweight='bold',ha='center',va='center',color=INK); wire(a,[(60,75),(84,75)],'48',4); a.plot([72,72],[71,79],color='white',lw=9,zorder=2.1); wire(a,[(60,115),(72,115),(72,50.4),(84,50.4)],'48',2.4); a.plot([72,72],[60,90],color=C['48'],lw=2.4,zorder=2.2); a.plot([84,110],[59.5,59.5],color=INK,lw=1.1,ls='--',zorder=4)
    a.text(66,102,'F5 contactor se\npehle: E-stop par\ncomputer chalta\nrehta hai',fontsize=9.6,color=MU,ha='left',va='center',linespacing=1.2) if False else None
    for i,(F,A,n,cb,ch) in enumerate(ROW):
        y=258-i*20-14 if False else 196-i*18.2; a.add_patch(FancyBboxPatch((88,y-4.2),18,8.4,boxstyle='round,pad=0,rounding_size=1.2',fc='white',ec=C['48'],lw=1.2,zorder=4)); a.text(97,y,f'{F}  {A}',fontsize=10,ha='center',va='center',color=INK,zorder=5)
        wire(a,[(106,y),(178,y)],'48',2.4,f'{n}, {cb}',(142,y)); chips(a,178,y,ch,'48',w=25.5 if len(ch)>7 else 27,g=4 if len(ch)>7 else 4.5)
    y=196-8*18.2; a.add_patch(FancyBboxPatch((88,y-4.2),18,8.4,boxstyle='round,pad=0,rounding_size=1.2',fc='white',ec=C['48'],lw=1.2,zorder=4)); a.text(97,y,'F5  10 A',fontsize=10,ha='center',va='center',color=INK,zorder=5); wire(a,[(106,y),(126,y)],'48',2.4,'14 AWG',(118,y))
    box(a,126,18,34,42,'DC-DC board','24 V, 12 V,\n5 V'); box(a,126,226,40,16,'Brake resistor','100 W, regen ke liye',fs=11.5); 
    wire(a,[(104,204),(104,208.5),(118,208.5),(118,234),(126,234)],'48',2.2); a.text(120,220,'14 AWG',fontsize=10.6,color=C['48'],va='center'); a.text(178,234,'F5 ki line contactor se pehle nikalti hai. Isliye E-stop dabane par motors band hote hain,\npar computer aur sensors chalte rehte hain.',fontsize=11,color=MU,va='center',linespacing=1.4)
    wire(a,[(160,54),(176,54)],'24',2.4,'24 V',(168,54)); chips(a,176,54,['Sir ka power board (5 V wahin banta hai)'],'24',w=96,h=9)
    wire(a,[(160,39),(176,39)],'12',2.4,'12 V',(168,39)); 
    for i,s in enumerate(['Jetson T4000\n16 AWG, 90 W max','Motion board\n20 AWG','Switch, Wi-Fi\n20 AWG','2 body fans\nPWM','2 foot boards\n22 AWG']): chips(a,176+i*38,39,[s],'12',w=34,h=11); 
    for i in range(4): a.plot([210+i*38,214+i*38],[39,39],color=C['12'],lw=2.4,zorder=2)
    wire(a,[(160,24),(176,24)],'5',2.4,'5 V',(168,24)); chips(a,176,24,['Boards ka logic, IMU, BMS data'],'5',w=72,h=9)
    return f
def data():
    f,a=page('Humanoid V3: data wiring aur CAN bus','Motors CAN 2.0, 1 Mbps, har bus par ek chain. 120 ohm resistor chain ke dono sire par. Dono haath alag RS485 line par hain. CAN 5 khaali hai.')
    box(a,14,170,52,38,'Jetson T4000 64GB','AI, dekhna, chalne ki\nplanning, faisle'); box(a,14,112,52,26,'Ethernet switch','5 port, 1 Gbps'); box(a,92,100,34,126,'Motion board','3 x STM32H723\n9 CAN, 2 RS485\nUSB hub\n1 kHz control'); 
    wire(a,[(40,170),(40,138)],'eth',2.6,'Ethernet',(42,154),'left',dy=0); wire(a,[(66,125),(92,125)],'eth',2.6,'Ethernet',(79,125))
    B=[(8,'Left arm',ARM),(0,'Right arm',ARM),(7,'Left leg A',LA),(6,'Left leg B',LB+['Foot board\n4 load cells']),(1,'Right leg A',LA),(2,'Right leg B',LB+['Foot board\n4 load cells']),(4,'Waist',['Kamar yaw']),(3,'Neck',['Gardan\nyaw','Gardan\npitch']),]
    for i,(b,n,ch) in enumerate(B): y=219-i*14.2; wire(a,[(126,y),(178,y)],'can',2.2,f'CAN {b}: {n}',(152,y)); chips(a,178,y,ch,'can')
    for k,(n,t) in enumerate((('RS485-1','Right hand'),('RS485-2','Left hand'))):
        y=219-(8+k)*14.2 if k==0 else 219-8*14.2; x0=178+k*98
        if k==0: wire(a,[(126,y),(178,y)],'sig',2.2,'RS485: haath',(152,y))
        chips(a,x0,y,[f'{t}: Revo 2'],'sig',w=44); chips(a,x0+48,y,['Kalai camera'],'usb',w=30); a.plot([x0+44,x0+48],[y,y],color=C['usb'],lw=2.2,zorder=2)
    a.text(376,y,'Har haath ki\napni cable',fontsize=9.8,color=MU,va='center')
    box(a,14,232,52,20,'Wi-Fi 6E / 5G','2 antennas'); wire(a,[(40,232),(40,208)],'usb',2.2,'USB 3',(42,220),'left',dy=0)
    wire(a,[(66,180),(92,180)],'usb',2.2,'USB 2',(79,180)); a.text(79,176,'haath ke\ncamera',fontsize=9.6,color=MU,ha='center',va='top',linespacing=1.15)
    box(a,14,50,52,30,'Sir ka USB3 hub','3 camera, mic, screen\n(page 3)'); wire(a,[(40,80),(40,96),(8,96),(8,182),(14,182)],'usb',2.6); a.text(43,90,'USB 3, gardan se',fontsize=10.6,color=C['usb'],va='center')
    for i,(t,s) in enumerate((('Pelvis IMU','SPI / UART'),('BMS','CAN / UART'),('Motor safe-off','Contactor se'),('E-stop','2 channel'))): x=92+i*50; box(a,x,40,42,20,t,s,fs=11.5); wire(a,[(x+21,60),(x+21,70+i*6),(100+i*6,70+i*6),(100+i*6,100)],'sig',1.8)
    a.text(300,84,'Kaam ka batwara',fontsize=12.5,fontweight='bold',color=INK); a.text(300,77,'Jetson T4000: kahan jaana hai aur har joint ka\ntarget, 50 se 100 baar har second.\nMotion board: target ko 1000 baar har second\nmotors tak bhejta hai.\nMotor driver: current control motor ke andar.\nJetson ruk jaye to motion board robot ko dheere\nbithaye. Iska software abhi likhna hai.',fontsize=11,color=MU,va='top',linespacing=1.45)
    return f
def head():
    f,a=page('Humanoid V3: sir ki wiring','Gardan se sirf teen cables aati hain: 24 V +, 0 V aur USB 3. 16 wires sir ke andar CAD mein lagi hain. Face motors aur bada computer ab sir mein nahi hain.')
    box(a,14,196,44,24,'Gardan ki cable','24 V 16 AWG, USB 3'); box(a,92,190,50,36,'Head power board','24 V se 5 V'); box(a,92,92,50,56,'USB 3 hub','5 port, 5 Gbps'); wire(a,[(58,212),(92,212)],'24',2.8,'24 V',(75,212)); wire(a,[(24,196),(24,120),(92,120)],'usb',2.8,'USB 3 (Jetson T4000 se)',(58,120)); wire(a,[(117,190),(117,148)],'5',2.4,'5 V',(119,169),'left',dy=0)
    for i,(t,s) in enumerate((('Display 5.5 inch AMOLED','1080 x 1920, aankhein aur bhaav'),('Ear light rings, 2','rang se batati hain: sun raha hai, soch raha hai'),('Head fan 40 mm','PWM + tacho'))):
        y=226-i*17; ys=220-i*10; x=[160,166,172][i]; wire(a,[(142,ys),(x,ys),(x,y),(232,y)],'5',2.2); a.text(206,y+2.7,'5 V',fontsize=10.6,color=C['5'],ha='center',va='center'); box(a,232,y-6.8,140,13.6,t,s,fs=11.5)
    D=[('usb','USB 3','Depth camera Gemini 335','maathe par, visor ke peeche'),('usb','USB 2','Wide camera left, 120 deg','chehre ke baayi taraf'),('usb','USB 2','Wide camera right, 120 deg','chehre ke daayi taraf'),('usb','USB 2','Mic array XVF3800','4 mics, awaaz ki disha'),('usb','USB 2','Raspberry Pi Zero 2 W','chehra banata hai')]
    for i,(c,n,t,s) in enumerate(D):
        y=166-i*17; ys=142-i*9; x=[160,166,172,166,160][i]; wire(a,[(142,ys),(x,ys),(x,y),(232,y)],c,2.2); a.text(206,y+2.7,n,fontsize=10.6,color=C[c],ha='center',va='center'); box(a,232,y-6.8,140,13.6,t,s,fs=11.5)
    y0=98; wire(a,[(372,y0),(392,y0),(392,226),(372,226)],'mipi',2.2); a.text(395,162,'HDMI',fontsize=10.6,color=C['mipi'],va='center')
    wire(a,[(372,115),(382,115),(382,70),(372,70)],'srv',2.2); a.text(384,74,'Audio',fontsize=10.6,color=C['srv'],va='bottom'); box(a,232,63.2,140,13.6,'Speaker 36 mm, 3 W','thodi ke andar',fs=11.5); box(a,232,46.2,140,13.6,'IMU BNO086','I2C se Pi Zero 2 W tak: sir ka jhukaav',fs=11.5)
    wire(a,[(302,91.2),(302,88),(226,88),(226,53),(232,53)],'sig',2.2); a.text(223,72,'I2C',fontsize=10.6,color=C['sig'],ha='right',va='center')
    return f
if __name__=='__main__':
    with PdfPages('/home/user/humanoid_v3/Humanoid_V3_wiring_diagram.pdf') as P:
        for n,g in(('power',power),('data',data),('head',head)): f=g(); P.savefig(f); f.savefig(f'/tmp/body/d_{n}.png',dpi=130); plt.close(f)
        P.infodict()['Title']='Humanoid V3 wiring diagram'
    print('ok')
