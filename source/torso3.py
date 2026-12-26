"""V3 torso + pelvis shells: one smooth white body, dark waist, open neck line. Air enters under the waist, leaves at the back."""
from torso2 import grid2
from skinlib import *
SK=dict(rho=1.05,rough=.30); DK=dict(rho=1.05,rough=.40); LIGHT=(.62,.90,1.)
TK=[(1040,-2,62,61,27,27,2.3,2.3),(1056,-6,66,73,32,31,2.35,2.4),(1074,-16,84,97.6,39,37,2.7,3.3),(1089,-25,95,115.4,43,37.5,3.3,4.9),(1104,-29,98,118.2,44.5,37.5,3.3,5.),(1130,-30,99,118.8,45,37,3.3,5.),(1200,-31,100,121.4,45,36,3.2,5.),(1255,-31,100,128.5,48,36,3.1,5.),(1295,-30,98,135.8,53,37,2.9,4.6),(1340,-28,95,138.6,59,38,2.7,4.5),(1388,-24,92,139,60,34,2.6,4.1),(1425,-20,85,138.6,48,29,2.6,3.7),(1452,-14,76,136,29,21,2.7,3.3),(1467,-8,70,132.6,16,14,2.9,3.2),(1475,-3,65,125,9,9,3.,3.),(1480,2,60,110,5,5,3.,3.),(1481.8,4,58,92,3,3,3.,3.)]
def chest_grid():
    # upper part keeps the tight smoothing (shoulder plate sits close under it), lower part gets the soft one with keys pushed out so it does not shrink
    A=grid2(TK,nu=144,nv=64,smooth=1.3); K=[list(r) for r in TK]
    for _ in range(6):
        B=grid2(K,nu=144,nv=64,smooth=2.6); z=B[0,:,2]; zA=A[0,:,2]
        for r in K:
            if not 1060<r[0]<1180: continue
            f=lambda G,zz,k:float(np.interp(r[0],zz,(G[...,0].max(0),-G[...,1].min(0),G[...,1].max(0))[k]))
            for k,c in((0,3),(1,4),(2,5)): r[c]+=.8*max(-1.5,f(A,zA,k)-f(B,z,k))
    w=np.clip((A[0,:,2]-1300)/90,0,1); w=w*w*(3-2*w); return A*w[None,:,None]+B*(1-w)[None,:,None]
P=chest_grid(); O=solid(P); o=W(obj=O); IN=solid(offset(P,2.,ext=0)); i=W(obj=IN).intersect(bx(-300,300,-300,300,1000,1479.6)).union(cyl(57,(0,30,1030),(0,0,1),14)); sh=o.cut(i)
for s in(1,-1): sh=sh.cut(cyl(40.5,(s*125,35,1415),(s,0,0),40))
NC=(0,4,0); ndk=[(0,1400),(57,1400),(57,1428),(58.5,1440),(63,1458),(69.5,1472),(80,1483),(80,1500),(0,1500)]; nd=rev(ndk,NC,(0,0,1)); sh=sh.cut(nd)
nw=rev([(57,1426),(59,1426)]+[(r+1.9,z) for r,z in ndk[3:6]]+[(82,1481.5),(80,1483)]+[(r,z) for r,z in ndk[5:2:-1]],NC,(0,0,1)).intersect(W(obj=solid(offset(P,.0,ext=0))))
# waist seam: dark abdomen below, white chest above; swoops up at the sides
H=[(0,1131),(45,1128),(85,1118),(118,1112),(150,1112)]; cs=PchipInterpolator(*np.array(H).T); X=np.linspace(-150,150,61); h1=[(float(x),float(cs(abs(x)))) for x in X]
low=lambda k:W('XZ',origin=(0,300,0)).polyline([(-200,1000),(-200,1112+k)]+[(x,z+k) for x,z in h1]+[(200,1112+k),(200,1000)]).close().extrude(600)
abd=big(sh.intersect(low(-.5))); up=sh.cut(low(.5))
bat=W('XZ',origin=(0,200,0)).polyline([(-97,1136),(97,1136),(101,1299),(-101,1299)]).close().extrude(80).edges('|Y').fillet(14); bat2=W('XZ',origin=(0,200,0)).polyline([(-97.9,1135.1),(97.9,1135.1),(101.9,1299.9),(-101.9,1299.9)]).close().extrude(80).edges('|Y').fillet(14.9)
FB=[bx(-300,300,-300,36.55,1000,1600),bx(-300,300,37.45,300,1000,1600)]; sp=lambda s:[q for q in s if q.Volume()>1500]
def halfshell(k):
    h=o.cut(i).cut((bx(-300,300,36.55,300,1000,1600),bx(-300,300,-300,37.45,1000,1600))[k])
    for s_ in(1,-1): h=h.cut(cyl(40.5,(s_*125,35,1415),(s_,0,0),40))
    h=h.cut(nd); v=val(h).Volume(); h2=h.cut(low(.5)); print('half',k,round(v/1000),round(val(h2).Volume()/1000)); return h2
PT=lambda h:h.cut(bx(125,150,66,90,1437,1457).edges('|X').fillet(8)).cut(bx(-150,-125,66,90,1437,1457).edges('|X').fillet(8))
fr=sp(pieces(halfshell(0))); up=PT(halfshell(1)); print('halves',[round(q.Volume()/1000) for q in fr],[round(q.Volume()/1000) for q in pieces(up)])
v_=val(up).Volume(); up0=up; up=up.cut(bat2); door=big(up0.cut(W('XZ',origin=(0,300,0)).rect(900,900).extrude(500).translate((0,0,1300)).cut(bat))); print('door cut',round(v_/1000),round(val(up).Volume()/1000),round(val(door).Volume()/1000)); grip=val(slot((0,128,1276),84,20,22,r=9.5).cut(slot((0,130,1276),80,16,30,r=7.8)).intersect(bx(-80,80,130.6,150,1240,1300))) ; door=door.cut(slot((0,138,1276),80.4,16.4,24,r=8)).cut(W(obj=grip))
up=up.cut(bx(-63,63,100,200,1312.4,1376.6).edges('|Y').fillet(10)).cut(cyl(17.4,(-100,110,1346),(0,1,0),80)).cut(cyl(9,(100,110,1360),(0,1,0),80)).cut(cyl(14,(100,110,1332),(0,1,0),80))
# side seam between front and back shell
SE=[(36,1100),(36,1200),(37,1300),(38,1400),(38,1500)]; g=ribbon(SE,.9,'YZ',500,-250); reg=region([(-200,1100)]+SE+[(-200,1500)],'YZ',500,-250)
bk=sp(pieces(up))
print('front',[round(q.Volume()/1000) for q in fr],'back',[round(q.Volume()/1000) for q in bk],'abdomen',round(val(abd).Volume()/1000),'door',round(val(door).Volume()/1000))
# light line on the chest
LB=bx(-23,23,-120,-60,1377.6,1380.4).edges('|Y').fillet(1.35); LB2=bx(-23.5,23.5,-120,-60,1377.1,1380.9).edges('|Y').fillet(1.85); li=big(W(obj=O).cut(W(obj=solid(offset(P,1.6,ext=0)))).intersect(LB)); fr=[val(big(W(obj=q).cut(LB2))) if q.Center().y<20 and q.BoundingBox().ymin<-70 else q for q in fr]
from tess import load
bz=W(obj=comp(*[val(cyl(3.4,p,(s_,0,0),4.4)) for s_ in(1,-1) for p in ring_pts((s_*129,35,1415),(s_,0,0),(0,1,0),49,8,22.6)])); fr=[big(W(obj=q).cut(bz)) for q in fr]; bk=[big(W(obj=q).cut(bz)) for q in bk]
add('v3_chest_front',fr,'torso','cover',PEARL,**SK); add('v3_chest_back',bk,'torso','cover',PEARL,**SK); abd=big(W(obj=val(abd)).cut(W(obj=load('chest_side_plate_L'))).cut(W(obj=load('chest_side_plate_R')))); add('v3_abdomen',abd,'torso','cover',GRAPH,**DK); add('v3_battery_door',door,'torso','cover',PEARL,**SK); add('v3_battery_grip',grip,'torso','cover',GRAPH,**DK); nw=nw.cut(W(obj=comp(*fr))).cut(W(obj=comp(*bk))); add('v3_neck_dish',big(nw),'torso','cover',GRAPH,**DK)
add('status_light_chest',li,'torso','sensor',LIGHT,rho=1.2,rough=.3)
q=bx(-62.4,62.4,111,140,1313,1376).edges('|Y').fillet(9.4).cut(bx(-60,60,90,160,1315.4,1373.6).edges('|Y').fillet(7))
for k in range(8): q=q.union(W('YZ',origin=(-61,0,0)).polyline([(118,1319.5+k*7),(136,1315.5+k*7),(136,1316.9+k*7),(118,1320.9+k*7)]).close().extrude(122).intersect(bx(-61,61,90,160,1314,1375)))
add('v3_exhaust_grille',big(q.intersect(W(obj=solid(offset(P,.8,ext=0))))),'torso','thermal',GRAPH,rho=1.05,rough=.5)
# air seals between shell and frame
inn=W(obj=solid(offset(P,2.2,ext=0))); sl=[]
sl+=pieces(inn.intersect(bx(-150,150,3,160,1303.6,1305.4)).cut(bx(-130.4,130.4,-60,114.4,1290,1320)).cut(cyl(14.5,(100,100,1332),(0,1,0),80)))
sl+=pieces(inn.intersect(bx(-150,150,-130,5.4,1100.5,1102.5)).cut(bx(-113.4,113.4,-46.4,130,1090,1120)))
sl+=pieces(inn.intersect(bx(-94,94,107.6,160,1378.9,1380.6)).cut(bx(-60.4,60.4,90,112.4,1370,1390)))
for s_ in(1,-1): sl+=pieces(inn.intersect(bx(*sorted((s_*113.4,s_*150)),3,5.2,1100,1295.6)))
add('v3_air_seals',[q for q in sl if q.Volume()>60],'torso','thermal',(.06,.06,.065),rho=.5,rough=.9)
# ================= NECK: ribbed TPU sleeve =================
q=[]; n=15
for k in range(n):
    w=k/(n-1); z=1429+k*(1469.7-1429)/(n-1); b=(0,1.5)[k%2]; q.append((z,0,4,54.5-10.5*w+b,55-11*w+b,54-10*w+b,2.1+.2*w,2.1+.2*w))
NP=grid(q,nu=60,nv=57,smooth=0); add('v3_neck_sleeve',W(obj=solid(NP)).cut(W(obj=solid(offset(NP,1.3)))),'torso','cover',SOFT,rho=.9,rough=.8)
# ================= PELVIS =================
PK=[(953.6,30,30,156.5,64.6,64.6,3.5,3.5),(960,30,30,158.5,66,66,3.,3.),(975,30,30,159.6,67.4,67.4,3.,3.),(990,30,30,158.6,66.6,66.6,3.,3.),(1006,30,30,154,62.5,62.5,2.9,2.9),(1016,30,30,150,59,59,2.8,2.8),(1024.4,30,30,141.5,53.5,53.5,2.7,2.7),(1029,30,30,128,46.5,46.5,2.6,2.6),(1031.3,30,30,108,40,40,2.5,2.5)]
P2=grid2(PK,nu=132,nv=40); o2=W(obj=solid(P2)); i2=W(obj=solid(offset(P2,2.,ext=6))).intersect(bx(-300,300,-300,300,900,1028.9)); ps=o2.cut(i2).cut(cyl(46,(0,30,1000),(0,0,1),60))
for s in(1,-1): ps=ps.cut(cyl(38.8,(s*HIP[0],30,1000),(0,0,1),22.6))
add('v3_pelvis_shell',big(ps),'pelvis','cover',GRAPH,**DK)
save()
