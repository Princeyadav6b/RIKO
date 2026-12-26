"""V3 head: black visor with a 5.5 inch portrait AMOLED, stereo wide cameras, Gemini 335 depth camera, mic array, speaker. No servos, no computer."""
from torso2 import grid2
from skinlib import *
AL=dict(metal=.75,rough=.42); CF=dict(rho=1.55,metal=0.,rough=.34); LIGHT=(.62,.90,1.)
S=lambda n,s,c,g='sensor',l='head',**k: add('head_'+n,s,l,g,c,**k)
# ---------- chassis ----------
b=bx(-42,42,-36,40,1474.5,1478.5).edges('|Z').fillet(15).cut(cyl(17,(0,-4,1470),(0,0,1),20)).cut(bx(-18,18,16,33,1470,1482).edges('|Z').fillet(8)).cut(W('XY').workplane(offset=1470).center(0,2).rect(56,58,forConstruction=True).vertices().circle(1.65).extrude(12))
b0=b; S('chassis_base',b,ALU,'frame',**AL)
def upright(s):
    a=W('YZ',origin=(s*42 if s>0 else -44,0,0)).polyline([(-30,1478.5),(34,1478.5),(36,1560),(36,1660),(28,1683),(-30,1683),(-30,1664),(-50,1654),(-50,1530)]).close().extrude(2)
    for y,z,w,h in((0,1512,40,40),(-6,1572,62,54),(-6,1636,62,50)): a=a.cut(W('YZ',origin=(s*43-5,0,0)).center(y,z).rect(w,h).extrude(10).edges('|X').fillet(9))
    a=a.cut(bx(*sorted((s*40,s*46)),-52,-46.6,1597.,1627.))
    return a.union(bx(*sorted((s*30,s*43)),-24,-14,1478.5,1481.5)).union(bx(*sorted((s*38,s*43)),18,28,1478.5,1481.5))
S('chassis_sides',[val(upright(1)),val(upright(-1))],ALU,'frame',**AL)
sh=bx(-44,44,-30,30,1683,1685).cut(bx(-32,32,-14,20,1680,1690).edges('|Z').fillet(9)).union(bx(-44,44,-62,-28,1662.8,1664.8).cut(bx(-30,30,-54,-38,1660,1668).edges('|Z').fillet(7)))
for s in(1,-1): sh=sh.union(bx(*sorted((s*44,s*46)),-46,-28,1652,1664.8))
sh=sh.cut(upright(1)).cut(upright(-1)); S('chassis_top',sh,ALU,'frame',**AL)
bp=bx(-41.8,41.8,30,31.5,1486,1660).cut(comp(*[bx(-14,14,28,34,z-5,z+5).edges('|Y').fillet(4.5).val() for z in(1551,1613,1654)])); S('board_plate',bp,CFP,'frame',**CF)
# ---------- display ----------
DZ=1598.; DY=-81.5
S('display_AMOLED_5in5',bx(-35.42,35.42,DY,DY+1.03,DZ-64,DZ+64),(.004,.004,.006),'compute',mass=24,rough=.08)
eye=lambda s: W('XZ',origin=(s*18.5,DY-.02,DZ+14)).slot2D(27,13.5,90).extrude(.25)
S('display_eyes',[val(eye(1)),val(eye(-1))],LIGHT,'compute',mass=0.,rough=.3)
dp=bx(-37,37,DY+1.1,DY+2.6,DZ-66,DZ+66).cut(comp(*[bx(-26,26,DY,DY+4,z-24,z+24).edges('|Y').fillet(8).val() for z in(DZ-30,DZ+34)]))
for s in(1,-1):
    for z in(DZ-56,DZ+50): dp=dp.union(bx(*sorted((s*35.5,s*37)),DY+1.1,-46,z-7,z+7)).union(bx(*sorted((s*35.5,s*41.9)),-49,-46,z-7,z+7))
S('display_bracket',dp,ALU,'frame',**AL)
S('display_HDMI_board',[bx(-31,31,-74.5,-73,DZ-42,DZ+42),bx(-26,-11,-73,-67,DZ-40,DZ-29),bx(4,24,-73,-70,DZ-8,DZ+12),bx(-22,-12,-73,-70,DZ+22,DZ+36)],PCBB,'compute',rho=1.9)
# ---------- cameras ----------
for s,t in((1,'L'),(-1,'R')):
    S('wide_camera_'+t,[bx(s*54-12.5,s*54+12.5,-50.6,-49,1600,1624),bx(s*54-9,s*54+9,-55,-50.6,1603,1621)],PCB,rho=1.7); S('wide_camera_lens_'+t,cyl(7,(s*54,-55,1612),(0,-1,0),9).union(cyl(8.4,(s*54,-64,1612),(0,-1,0),4)),BLK,rho=1.9,rough=.2,metal=.4); S('wide_camera_glass_'+t,cyl(6.6,(s*54,-68,1612),(0,-1,0),.8),(.02,.03,.08),rho=2.4,rough=.03)
    S('wide_camera_mount_'+t,bx(*sorted((s*41.9,s*66)),-48.9,-46.9,1602,1622).cut(bx(*sorted((s*48,s*60)),-52,-44,1606,1618)).union(bx(*sorted((s*44,s*46)),-48,-38,1602,1610)),ALU,'frame',**AL)
S('depth_camera_Gemini335',bx(-45,45,-62,-32,1665,1690).edges('|Y').fillet(11.5),(.12,.12,.13),mass=97,metal=.5)
S('depth_camera_lenses',[cyl(3.6,(x,-62.6,1677.5),(0,1,0),.6) for x in(-25,25,8,-9)],(.015,.02,.06),rho=2.4,rough=.03)
# ---------- sound ----------
S('mic_array_XVF3800',cyl(46,(0,24,1686.4),(0,0,1),1.6).union(bx(-14,14,10,30,1688,1690.5)),PCB,rho=2.0)
S('mic_capsules',[cyl(2,(x,24+y,1688),(0,0,1),1.2) for x in(-31,31) for y in(-31,31)],GOLD,rho=2.)
S('speaker_36mm_4ohm',[cyl(18,(0,-56,1499),(0,0,1),3),cyl(13,(0,-56,1502),(0,0,1),14)],BLK,mass=38,metal=.4)
S('speaker_mount',bx(-26,26,-76,-33,1497,1499).edges('|Z').fillet(9).cut(cyl(16.5,(0,-56,1490),(0,0,1),20)).union(bx(-24,24,-35,-33,1478.6,1499).cut(bx(-15,15,-40,-30,1484,1493))),ALU,'frame',**AL)
# ---------- boards ----------
S('power_board_24V_to_5V',[bx(-32,32,33,34.6,1490,1540)]+[bx(x,x+20,34.6,45,1497,1517) for x in(-28,-4)]+[cyl(5,(x,34.6,1530),(0,1,0),12) for x in(-22,-9,4)]+[bx(20,30,34.6,42,1500,1530)],(.09,.012,.012),'power',rho=1.9)
S('usb3_hub',[bx(-36,36,33,34.6,1556,1604)]+[bx(-34+i*14,-23+i*14,34.6,40,1588,1602) for i in range(5)]+[bx(-8,6,34.6,37,1568,1580)],PCB,'compute',rho=1.9)
S('display_computer_PiZero2W',[bx(-32.5,32.5,33,34.4,1618,1648),bx(-10,5,34.4,36,1626,1640),bx(-26,-15,34.4,37.6,1618,1624)],(.02,.16,.06),'compute',mass=11)
S('imu_BNO086',bx(-12,12,-29.8,-27.8,1666,1682),PCB,rho=2.); 
# ================= SHELL =================
HK=[(1484,-10,0,47,52,50,2.4,2.4),(1488,-9,0,51.5,61,56,2.4,2.4),(1500,-8,0,58,74,67,2.35,2.4),(1525,-7,0,65.5,85,80,2.3,2.4),(1560,-6,0,72.5,92,89.5,2.3,2.4),(1600,-6,0,77,95.5,95,2.3,2.4),(1635,-6,0,78,94.5,96,2.3,2.4),(1665,-5,0,74.5,88.5,92,2.3,2.4),(1690,-4,1,66,77,82,2.3,2.4),(1707,-2,2,53,61,66,2.3,2.35),(1717,0,3,38,43,47,2.2,2.2),(1721.6,1,4,22,24,27,2.1,2.1),(1723,2,4,5,6,6,2.,2.)]
P=grid2(HK,nu=120,nv=64,smooth=1.1); o=W(obj=solid(P)); i=W(obj=solid(offset(P,2.2,ext=0))).intersect(bx(-200,200,-200,200,1400,1720.4)); 
sh=o.cut(i).cut(region([(-200,1400),(-200,1486.4),(-60,1486.4),(14,1493),(50,1509),(84,1530),(200,1590),(200,1400)],'YZ',400,-200)).cut(region([(-46,1400),(-46,1494),(54,1494),(54,1400)],'YZ',94,-47))
SM=[(46,1740),(42,1712),(28,1672),(14,1625),(5,1575),(-1,1530),(1,1490),(4,1460)]; cut=region([(-250,1740)]+[(float(a),float(b)) for a,b in zip(PchipInterpolator(np.arange(8),[q[0] for q in SM])(np.linspace(0,7,40)),PchipInterpolator(np.arange(8),[q[1] for q in SM])(np.linspace(0,7,40)))]+[(-250,1460)],'YZ',400,-200)
gap=ribbon(SM,.9,'YZ',400,-200,n=40); vis=big(sh.intersect(cut).cut(gap)); back=big(sh.cut(cut).cut(gap))
# exact normals of the smooth head surface, so that glass reflections are not broken by the triangle mesh round the windows (render.py, viewer/pack.py)
PF=grid2(HK,nu=480,nv=420,smooth=1.1*420/64); NF=normals(PF); np.savez('/tmp/body/w/visor_nrm.npz',p=PF.reshape(-1,3).astype(np.float32),n=NF.reshape(-1,3).astype(np.float32))
# clear windows in the visor: display + two cameras in one field, depth camera above
WN=W('XZ',origin=(0,-40,0)).center(0,DZ).rect(72.5,130).extrude(120).edges('|Y').fillet(9)
for s in(1,-1): WN=WN.union(cyl(10.5,(s*54,-40,1612),(0,-1,0),120))
WD=W('XZ',origin=(0,-40,0)).center(0,1677.5).rect(80,20).extrude(120).edges('|Y').fillet(9.5)
win=[q for w in(WN,WD) for q in pieces(vis.intersect(w)) if q.Volume()>40]; vis=vis.cut(WN).cut(WD)
for k in range(5): vis=vis.cut(slot((-16+8*k,-60,1488),3.4,24,30,'XY',r=1.6))
add('v3_head_visor',big(vis),'head','cover',GLOSS,rho=1.2,rough=.05); add('v3_head_visor_window',win,'head','cover',(.012,.014,.018),rho=1.2,rough=.03,alpha=.42)
for k in range(6): back=back.cut(slot((-20+8*k,80,1519),3.4,20,80,r=1.6)).cut(slot((-20+8*k,80,1650),3.4,33,60,r=1.6))
for x in(-31,31): back=back.cut(cyl(1.1,(x,55,1680),(0,0,1),60))
for s in(1,-1): back=back.cut(cyl(23.4,(s*60,44,1604),(s,0,0),40))
add('v3_head_back',big(back),'head','cover',PEARL,**PM)
for s,t in((1,'L'),(-1,'R')):
    c=disc_cap((s*69.5,44,1604),(s,0,0),25.2,7,t=1.8,crown=1.2); g=rev([(18.6,5.8),(21.2,5.8),(21.2,11),(18.6,11)],(s*69.5,44,1604),(s,0,0)); add('v3_ear_pod_'+t,big(c.cut(g).cut(big(back))),'head','cover',GLOSS,rho=1.2,rough=.08)
    add('v3_ear_light_'+t,rev([(18.8,6.),(21.,6.),(21.,7.7),(18.8,8.)],(s*69.5,44,1604),(s,0,0)),'head','cover',LIGHT,rho=1.2,rough=.3)
o_,i_=tube_shell([(1470,0,3,48.,43.2,43.4,4.,4.),(1482,0,3,49.2,45.2,45.4,3.8,3.8),(1496,0,3,51,47.5,48,3.4,3.4)],1.4,nv=16); add('v3_head_collar',big(o_.cut(i_).cut(b0).cut(upright(1)).cut(upright(-1))),'head','cover',GRAPH,**GM)
# 40 mm fan (NF-A4x10 5V PWM) behind the back slots: pulls room air up through the floor slots, over boards, display and cameras
fr_=bx(-20,20,64,74.4,1630,1670).edges('|Y').fillet(3).cut(cyl(18.6,(0,60,1650),(0,1,0),20)).union(cyl(9.5,(0,71.4,1650),(0,1,0),3))
for a_ in(0,90): fr_=fr_.union(W('XZ',origin=(0,74.4,0)).center(0,1650).transformed(rotate=(0,0,a_+45)).rect(40,2.4).extrude(3).intersect(cyl(19.5,(0,60,1650),(0,1,0),20)))
S('fan_40mm',big(fr_),BLK,'thermal',mass=10)
import math as _m; ro=cyl(9,(0,65,1650),(0,1,0),6)
for k in range(7):
    a_=_m.radians(k*360/7); ro=ro.union(W(cq.Plane(origin=(13*_m.cos(a_),68,1650+13*_m.sin(a_)),normal=(_m.cos(a_),0,_m.sin(a_)),xDir=(-_m.sin(a_),0,_m.cos(a_)))).transformed(rotate=(0,0,35)).rect(8,.8).extrude(4.6,both=True))
S('fan_40mm_rotor',big(ro),BLK,'thermal',mass=5)
S('fan_40mm_duct',big(bx(-22,22,74.4,100,1628,1672).edges('|Y').fillet(4).cut(bx(-19.5,19.5,70,110,1630.5,1669.5).edges('|Y').fillet(4)).intersect(i)),(.06,.06,.065),'thermal',rho=1.05)
# dark floor behind the neck: closes the view into the head, slots = air inlet
ow,iw=tube_shell([(1495.8,0,3,51,47.5,48,3.4,3.4),(1504,0,3,51.3,47.5,48.3,3.4,3.4),(1513,0,3,51.6,47.5,48.6,3.4,3.4)],1.4,nv=16); C_=[(16,1494.2),(50,1509.5),(84,1530.5),(200,1590.5)]
fl_=region(C_+[(y,z+1.8) for y,z in C_[::-1]],'YZ',300,-150).intersect(i).cut(ow).cut(bx(-60,60,-60,12,1480,1520))
wl=ow.cut(iw).cut(bx(-60,60,-60,12,1480,1520)).cut(region([(16,1496),(50,1511.3),(84,1532.3),(84,1560),(16,1560)],'YZ',300,-150))
for k in range(7): fl_=fl_.cut(bx(-25.6+8*k,-22.4+8*k,56,80,1490,1560))
add('v3_head_floor',[big(fl_),big(wl.cut(b0).cut(upright(1)).cut(upright(-1)))],'head','cover',GRAPH,**GM)
S('ear_light_boards',[val(rev([(16,1.4),(21.4,1.4),(21.4,2.8),(16,2.8)],(s*69.5,44,1604),(s,0,0))) for s in(1,-1)],PCB,rho=1.9)
save()
