"""V3 legs: CNC aluminium joints (black anodised) + carbon fibre side plates, RobStride 10P ankle motors, push rods inside the calf."""
from lib import *
hx,hy,hz=HIP; kz=KNEE[2]; az=ANK[2]
AL=dict(color=ALU,metal=.75,rough=.42); CF=dict(color=CFP,rho=1.55,metal=0.,rough=.34)
def A(n,s,l,g='frame',**k): add(n,s,l,g,k.pop('color'),mirror=k.pop('mirror',True),**k)
# ================= HIP =================
put_motor('hip_yaw','RS03',(hx,hy,965),(0,0,-1),(-1,0,0),'pelvis0','hip_yaw')
add('bearing_hip_yaw',cyl(48,(hx,hy,952.6),(0,0,1),8,40),'hip_yaw','frame',STEEL,mass=150,metal=1.,rough=.25,mirror=True)      # crossed roller 80x96x8
XO,XI=hx+34.3,hx-37.2; RY=hy+68; RB=RY+GT+42.5                      # RB: rear mounting face of the roll motor
p=cyl(45,(hx,hy,943.5),(0,0,1),9).union(bx(hx-33,hx+33,hy,RB+8,943.5,951.5).edges('|Z').fillet(8)).union(cyl(39.95,(hx,hy,952),(0,0,1),8.4)).union(cyl(33,(hx,hy,952),(0,0,1),12.8)).cut(cyl(12,(hx,hy,940),(0,0,1),40)).cut(comp(*[cyl(4.3,(a,b,942),(0,0,1),17.) for a,b,_ in ring_pts((hx,hy,942),(0,0,-1),(-1,0,0),15.2,6)]))
p=p.cut(cyl(31,(hx,hy,951.5+4),(0,0,1),4.9,22)) if False else p
for x in(hx-22,hx+22): p=p.cut(bx(*sorted((x-9,x+9)),hy+52,RB-14,940,955).edges('|Z').fillet(8))
arm=bx(hx-33,hx+33,RB,RB+8,hz+30,951.5).union(cyl(58.5,(hx,RB,hz),(0,1,0),8)).cut(cyl(50.7,(hx,RB-1,hz),(0,1,0),10)).cut(bx(hx-15,hx+15,RB-1,RB+9,hz-70,hz-30)).cut(bx(hx-15,hx+15,RB-1,RB+9,931.5,943.4).edges('|Y').fillet(4))   # lower: air + weight, upper: cable window
rib=lambda x:bx(x,x+5,hy+34,RB+8,931.5,945)
for x in(hx-33,hx+28): arm=arm.union(rib(x))
A('hip_yaw_bracket',p.union(arm),'hip_yaw',**AL)
put_motor('hip_roll','RS04',(hx,RY+GT,hz),(0,-1,0),(0,0,1),'hip_yaw','hip_yaw')
put_booster('hip_roll',(hx,RY+GT,hz),(0,-1,0),(0,0,1),'hip_yaw','hip_roll')
A('bolts_hip_roll',bolts(ring_pts((hx,RB+8,hz),(0,-1,0),(0,0,1),53,10,21),(0,1,0)),'hip_yaw',color=ALU,metal=.8,rough=.4)
pl=W('XZ',origin=(0,RY-.3,0)).center(hx,hz).circle(59).extrude(6).cut(W('XZ',origin=(0,RY+1,0)).center(hx,hz).circle(30).extrude(9))
rg=cyl(65,(hx-26,hy,hz),(1,0,0),24,60.4); wb=bx(hx-26,hx-2,hy+58,RY-1,hz-32,hz+32)
rg=rg.union(cyl(61,(XO-GT-47.5,hy,hz),(1,0,0),4.6,50.7))
hole=comp(*[cyl(2.25,(q[0],RY+1,q[2]),(0,-1,0),9) for q in ring_pts((hx,RY,hz),(0,-1,0),(0,0,1),54.5,12,15)]+[cyl(3.05,(q[0],RY+1,q[2]),(0,-1,0),6.2) for q in ring_pts((hx,RY,hz),(0,-1,0),(0,0,1),37.5,6)])
rl=pl.cut(hole).union(rg).union(wb.cut(cyl(60.4,(hx-40,hy,hz),(1,0,0),80)))
A('hip_roll_bracket',rl.cut(hole),'hip_roll',**AL)
put_motor('hip_pitch','RS04',(XO-GT,hy,hz),(1,0,0),(0,1,0),'hip_roll','hip_roll')
put_booster('hip_pitch',(XO-GT,hy,hz),(1,0,0),(0,1,0),'hip_roll','thigh')
# ================= THIGH =================
def link_plate(x,t,z0,z1,w0,w1,r0,r1,y=hy,win=True):
    a=W('YZ',origin=(x,0,0)).moveTo(y-w0,z0).lineTo(y+w0,z0).lineTo(y+w1,z1).lineTo(y-w1,z1).close().extrude(t)
    if r0: a=a.union(cyl(r0,(x,y,z0),(1,0,0),t))
    if r1: a=a.union(cyl(r1,(x,y,z1),(1,0,0),t))
    if win:
        L=abs(z1-z0)-(r0 or 12)-(r1 or 12)-16; n=max(1,int(L//78)); s=1 if z1>z0 else -1; q0=z0+s*((r0 or 12)+8)
        for i in range(n):
            c=q0+s*L*(i+.5)/n; f=(c-z0)/(z1-z0); ww=2*(w0+(w1-w0)*f)-24; hh=L/n-16
            if ww>10 and hh>14: a=a.cut(W('YZ',origin=(x-1,0,0)).center(y,c).rect(ww,hh).extrude(t+2).edges('|X').fillet(min(ww,hh)*.3))
    return a
to=link_plate(XO,6,hz,kz+92,30,27,59,None).cut(cyl(16,(XO-1,hy,hz),(1,0,0),10)); ti=link_plate(XI-5,5,hz,kz+92,28,27,36,None).cut(cyl(22,(XI-10,hy,hz),(1,0,0),14))
OP=lambda x,z: comp(*[cyl(2.25,(x-1,*q[1:]),(1,0,0),9) for q in ring_pts((x,hy,z),(1,0,0),(0,1,0),54.5,12,15)]+[cyl(3.0,(x-1,*q[1:]),(1,0,0),9) for q in ring_pts((x,hy,z),(1,0,0),(0,1,0),37.5,6)])
SPT=((-17,655),(17,655),(-17,765),(17,765)); SPS=((-13,238),(13,238),(0,136)); M5=lambda x,yz: comp(*[cyl(2.75,(x-1,hy+y,z),(1,0,0),9) for y,z in yz]); TB=[(y,z) for y in(-20,20) for z in(kz+98,kz+118)]
for y,z in SPT: to=to.union(cyl(8.5,(XO,hy+y,z),(1,0,0),6)); ti=ti.union(cyl(8.5,(XI-5,hy+y,z),(1,0,0),5))
CS=lambda x,d,yz,L: comp(*[csk((x,hy+y,z),(d,0,0),L) for y,z in yz])
to=to.cut(OP(XO,hz)).cut(M5(XO,TB)).cut(CS(XO+6,-1,SPT,6)); ti=ti.cut(CS(XI-5,1,TB,5)).cut(CS(XI-5,1,SPT,5))
A('thigh_plate_outer',to,'thigh',**CF); A('thigh_plate_inner',ti,'thigh',**CF)
A('bearing_hip_support',cyl(22,(XI-5,hy,hz),(1,0,0),7,15).union(cyl(15,(XI-5,hy,hz),(1,0,0),8.0,8)),'thigh',color=STEEL,rho=6.5,metal=1.,rough=.25)
kr=cyl(65,(hx-27,hy,kz),(1,0,0),25,60.4); kl=cyl(61,(XO-GT-47.5,hy,kz),(1,0,0),4.6,50.7)
bxk=bx(XI,XO,hy-26,hy+26,kz+60,kz+124).cut(bx(XI+5,XO-5,hy-40,hy+40,kz+67,kz+140)).cut(bx(XI-1,XO+1,hy-12,hy+12,kz+74,kz+140)).union(bx(hx-27,hx-2,hy-26,hy+26,kz+55,kz+70)).cut(cyl(60.4,(hx-60,hy,kz),(1,0,0),120))
for x in(XI,XO-12):
    for y in(-20,20): bxk=bxk.union(bx(x,x+12,hy+y-6,hy+y+6,kz+66,kz+124))
A('thigh_knee_clamp',kr.union(bxk).union(kl).cut(comp(*[cyl(2.1,(x,hy+y,z),(1,0,0),12.6) for x in(XI-.5,XO-12.1) for y in(-20,20) for z in(kz+98,kz+118)])),'thigh',**AL)
tb=[(XO,hy+y,z) for y in (-20,20) for z in (kz+98,kz+118)]; A('bolts_thigh',bolts([(XO+6,q[1],q[2]) for q in tb]+ring_pts((XO+6,hy,hz),(1,0,0),(0,1,0),54.5,12,15),(1,0,0)),'thigh',color=ALU,metal=.8,rough=.4)
A('thigh_spacers',comp(*[cyl(5,(XI,hy+y,z),(1,0,0),XO-XI,2.6) for y,z in SPT]),'thigh',color=GRY,metal=.8)
put_motor('knee','RS04',(XO-GT,hy,kz),(1,0,0),(0,1,0),'thigh','thigh')
put_booster('knee',(XO-GT,hy,kz),(1,0,0),(0,1,0),'thigh','shin')
# ================= SHIN =================
M1,M2=(36.,374.),(36.,314.); CR=36.; BY,BZ=72.,62.; XF=33.
def shin_plate(x,t,r):
    a=W('YZ',origin=(x,0,0)).polyline([(hy-28,kz),(hy+28,kz),(M1[0]+32,M1[1]+6),(M1[0]+32,300),(hy+24,238),(hy+13,150),(hy+12.5,az),(hy-12.5,az),(hy-13,150),(hy-22,238),(M1[0]-32,300),(M1[0]-32,M1[1]+6)]).close().extrude(t)
    a=a.union(cyl(r,(x,hy,kz),(1,0,0),t)).union(cyl(15,(x,hy,az),(1,0,0),t)).cut(cyl(8.05,(x-1,hy,az),(1,0,0),t+2))
    return a.cut(W('YZ',origin=(x-1,0,0)).center(hy,190).rect(13,46).extrude(t+2).edges('|X').fillet(6.3))
PM=lambda x,c: comp(*[cyl(2.25,(x-1,*q[1:]),(1,0,0),9) for q in ring_pts((x,*c),(1,0,0),(0,1,0),25.5,6,0)])
so=shin_plate(XO,6,59).cut(cyl(16,(XO-1,hy,kz),(1,0,0),10)).cut(cyl(18,(XO-1,*M1),(1,0,0),10)).cut(cyl(17,(XO-1,*M2),(1,0,0),10))
si=shin_plate(XI-5,5,34).cut(cyl(20,(XI-8,hy,kz),(1,0,0),14)).cut(cyl(18,(XI-8,*M2),(1,0,0),14)).cut(cyl(17,(XI-8,*M1),(1,0,0),14))
so=so.cut(PM(XO,M1)).cut(OP(XO,kz)).cut(CS(XO+6,-1,SPS,6)); si=si.cut(PM(XI-5,M2)).cut(CS(XI-5,1,SPS,5))
A('shin_plate_outer',so,'shin',**CF); A('shin_plate_inner',si,'shin',**CF)
A('bearing_knee_support',cyl(20,(XI-5,hy,kz),(1,0,0),7,13).union(cyl(13,(XI-5,hy,kz),(1,0,0),8,7)),'shin',color=STEEL,rho=6.5,metal=1.,rough=.25)
put_motor('ankle_A','10P',(XO+1.2,*M1),(1,0,0),(0,-1,0),'shin','crankA'); put_motor('ankle_B','10P',(XI-1.2,*M2),(-1,0,0),(0,-1,0),'shin','crankB')
A('shin_spacers',comp(*[cyl(5,(XI,hy+y,z),(1,0,0),XO-XI,2.6) for y,z in SPS]),'shin',color=GRY,metal=.8)
A('bolts_shin',bolts(ring_pts((XO+6,hy,kz),(1,0,0),(0,1,0),54.5,12,15)+ring_pts((XO+6,*M1),(1,0,0),(0,1,0),25.5,6,0),(1,0,0))+bolts(ring_pts((XI-5,*M2),(-1,0,0),(0,1,0),25.5,6,0),(-1,0,0)),'shin',color=ALU,metal=.8,rough=.4)
def crank(x0,x1,d,c):
    """hub on the motor flange (r 17), arm outside the plate"""
    lo,hi=sorted((x1,x1+d*6)); o=cyl(17,(x0,*c),(d,0,0),abs(x1-x0)+.01).union(cyl(17,(x1,*c),(d,0,0),6)).union(cyl(7.5,(x1,c[0]+CR,c[1]),(d,0,0),6)).union(W('YZ',origin=(lo,0,0)).polyline([(c[0],c[1]-12),(c[0]+CR,c[1]-7),(c[0]+CR,c[1]+7),(c[0],c[1]+12)]).close().extrude(6))
    return o.cut(cyl(5,(x0-d,*c),(d,0,0),30)).cut(cyl(3.05,(x1-d,c[0]+CR,c[1]),(d,0,0),12))
XA,XB=XO+9.4,XI-8.4                                   # crank arms run clear of the bolt heads
A('ankle_crank_A',crank(XO+1.5,XA,1,M1),'crankA',**AL); A('ankle_crank_B',crank(XI-1.5,XB,-1,M2),'crankB',**AL)
RXA,RXB=XA+12.,XB-12.; print('rod x rel. hip',round(RXA-hx,2),round(RXB-hx,2))
def rod(xa,xb,c):
    a=V(xa,c[0]+CR,c[1]); b=V(xb,BY,BZ); d=(b-a); L=d.Length; u=d.normalized(); r=cyl(4,tuple((a+u*11).toTuple()),u.toTuple(),L-22)
    for q in(a,b): r=r.union(cyl(8,(q.x-4,q.y,q.z),(1,0,0),8).edges().chamfer(1.))                 # M6 rod ends, 8 mm wide
    for q in(a,b): r=r.cut(cyl(3.05,(q.x-6,q.y,q.z),(1,0,0),12))
    return r,L
rA,LA=rod(RXA,hx+XF,M1); rB,LB=rod(RXB,hx-XF,M2); print('push rods mm',round(LA,1),round(LB,1))
A('ankle_rod_A',rA,'rodA',color=STEEL,rho=3.4,metal=1.,rough=.25); A('ankle_rod_B',rB,'rodB',color=STEEL,rho=3.4,metal=1.,rough=.25)
A('ankle_pin_A',cyl(3,(XA+3,M1[0]+CR,M1[1]),(1,0,0),15),'crankA',color=STEEL,rho=7.8,metal=1.); A('ankle_pin_B',cyl(3,(XB-3,M2[0]+CR,M2[1]),(-1,0,0),15),'crankB',color=STEEL,rho=7.8,metal=1.)   # pins turn with the cranks
# ================= ANKLE + FOOT =================
blk=bx(hx-16,hx+16,hy-14,hy+14,az-12,az+12).edges('|Z').fillet(4).cut(cyl(8,(XI-6,hy,az),(1,0,0),100)).cut(cyl(6.9,(hx,hy-40,az),(0,1,0),80))
A('ankle_cross',blk,'ankle',**AL)
A('ankle_cross_pins',cyl(8,(XI-5,hy,az),(1,0,0),XO+6-XI+5,4.6).union(cyl(6.9,(hx,hy-33,az),(0,1,0),66,4.)).cut(cyl(4.,(hx,hy-40,az),(0,1,0),80)).cut(cyl(4.6,(XI-10,hy,az),(1,0,0),110)),'ankle',color=STEEL,rho=7.8,metal=1.,rough=.3)
fp=bx(hx-41,hx+41,hy-158,hy+66,30,35).edges('|Z').fillet(31)
for y in(hy-33,hy+24): fp=fp.union(bx(hx-14,hx+14,y,y+9,35,az)).union(cyl(14,(hx,y,az),(0,1,0),9)).cut(cyl(7.0,(hx,y-1,az),(0,1,0),12))
for s in(1,-1):
    x=hx+s*XF; x0,x1=sorted((x-s*9,x-s*16)); fp=fp.union(bx(x0,x1,BY-8,BY+8,32,BZ).union(cyl(8,(x0,BY,BZ),(1,0,0),7))).union(cyl(3,(x-s*12,BY,BZ),(s,0,0),16))
LC=[(hx+x,hy+y) for x in(-27,27) for y in(-136,46)]
fp=fp.cut(bx(hx-17,hx+17,hy-126,hy-46,20,40).edges('|Z').fillet(12)).cut(comp(*[bx(*sorted((hx+s*22,hx+s*34)),hy-112,hy-6,20,40).edges('|Z').fillet(5.5) for s in(1,-1)])).cut(bx(hx-15,hx+15,hy-20,hy+18,20,33) if False else bx(hx-9,hx+9,hy-20,hy+18,20,40).edges('|Z').fillet(6))
fp=fp.cut(comp(*[cyl(5.05,(x,y,29),(0,0,1),3.05).union(W(obj=csk((x,y,35),(0,0,-1),5,3.3,6.3))) for x,y in LC]))
A('foot_frame',fp,'foot',**AL)
A('foot_load_cells',comp(*[cyl(11,(x,y,16),(0,0,1),14).union(cyl(5,(x,y,14.2),(0,0,1),17.8)) for x,y in LC]),'foot','sensor',color=STEEL,rho=5.2,metal=1.,rough=.25)
sole=bx(hx-45,hx+45,hy-172,hy+78,11,15.5).edges('|Z').fillet(32).cut(comp(*[cyl(5.05,(x,y,14.1),(0,0,1),3).union(W(obj=csk((x,y,11),(0,0,1),4.5,3.3,6.3))) for x,y in LC])); A('foot_sole_plate',sole,'foot',**CF)
rub=bx(hx-47,hx+47,hy-175,hy+81,0,11).edges('|Z').fillet(34).edges('<Z').chamfer(3.)
for i in range(9): rub=rub.cut(bx(hx-60,hx+60,hy-150+i*25,hy-146+i*25,-1,2.5))
A('foot_rubber',rub,'foot','skin',color=RUB,rho=.72,rough=.9)
A('foot_sensor_board',bx(hx-14,hx+14,hy-48.8,hy-39.8,36.,57.5),'foot','sensor',color=PCB,rho=1.9)
save(merge=False)
