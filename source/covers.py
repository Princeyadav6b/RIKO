import numpy as np
from lib import *
hx=100.; C=dict(rough=.42); cv=[]
def half(s,keep): return W(obj=val(s)).intersect(keep)
BIG=600
# ---------- legs ----------
th=shell([(hx,30,548,54,62,54,3.2),(hx,30,610,55,64,57,3.),(hx,30,710,58,70,62,2.7),(hx,30,797,59,71,64,2.7)],2.4)
th=th.cut(bx(0,200,62,200,500,596)) if False else W(obj=th).cut(cyl(95,(0,38,475),(1,0,0),220).intersect(bx(0,220,40,220,400,620)))
th=th.cut(cyl(120,(0,30,870),(1,0,0),220).intersect(bx(0,220,46,220,700,900)))
add('cover_thigh',th,'thigh','cover',WHITE,rho=1.15,mirror=True,**C)
cf=shell([(hx-1,36,205,72,56,68,6.5),(hx-1,36,280,74,59,69,6.5),(hx-1,36,350,74,60,70,4.6),(hx-1,36,405,71,58,64,3.6)],2.4)
cf=W(obj=cf).cut(cyl(97,(0,42,475),(1,0,0),220).intersect(bx(0,220,42,220,300,480)))
from kin import ankle_ik
def _sweep(k):                                            # space swept by the ankle push rod: the calf cover is relieved around it
    r=None
    for p,rr in((0,0),(-45,0),(-30,-15),(-30,15),(-15,0),(12,0),(25,0),(0,-15),(0,15),(25,-15),(25,15)):
        t=ankle_ik(p,rr)[k]; cy,cz={'A':(36.,357.),'B':(36.,247.)}[k]; x={'A':154.8,'B':43.3}[k]+{'A':0,'B':0}[k]; dx=(ROD_A,ROD_B)[k=='B']-x; T=t[2]; a=T@np.array([x+dx,cy+45.,cz,1.]); b=T@np.array([x+dx,78.,62.,1.]); d=b[:3]-a[:3]; L=np.linalg.norm(d); d=d/L
        c=W(obj=cq.Solid.makeSphere(11.5,V(0,0,0),V(0,0,1),-90,90,360).translate(V(*a[:3]))).union(cyl(7.5,tuple(a[:3]),tuple(d),110.)); r=c if r is None else r.union(c)
    return r
_b=lambda n:__import__('numpy').load('/tmp/body/m/'+n+'.npz')['v']
ROD_A,ROD_B=[float((_b(f'ankle_rod_{k}_L')[:,0].max()+_b(f'ankle_rod_{k}_L')[:,0].min())/2) for k in 'AB']
print('calf cover inside swept rod space, mm3:',[round(cf.intersect(_sweep(k)).val().Volume() if cf.intersect(_sweep(k)).solids().vals() else 0) for k in 'AB'])
add('cover_calf',cf,'shin','cover',WHITE,rho=1.15,mirror=True,**C)
tp=W('YZ',origin=(hx-43,0,0)).polyline([(-138,37),(-138,44),(-104,58),(-34,68),(-12,68),(-12,37)]).close().extrude(86).edges('|Z').fillet(9)
tp=tp.cut(W('YZ',origin=(hx-40.8,0,0)).polyline([(-135.5,30),(-135.5,42.6),(-104,55.8),(-34,65.7),(-5,65.7),(-5,30)]).close().extrude(81.6))
add('cover_foot',tp,'foot','cover',WHITE,rho=1.15,mirror=True,**C)
# knee cap (thigh side, front)
kc=cyl(74,(hx-30,30,475),(1,0,0),32,71.6).intersect(bx(0,200,-100,8,425,528))
add('cover_knee_guard',kc.union(bx(hx-10,hx+0,-34,-30,505,520)) if False else kc,'thigh','cover',DARK,rho=1.2,rough=.6,mirror=True)
# ---------- pelvis ----------
pv=shell([(0,30,968,161,70,74,3.4),(0,30,1030,159,74,76,3.4),(0,30,1066,126,74,76,3.0),(0,30,1086,96,72,74,2.6)],2.4)
add('cover_pelvis',pv,'pelvis','cover',WHITE,rho=1.15,**C)
# ---------- chest ----------
cy=-34
fs=[(0,cy,1092,142.8,30,30,3.4),(0,cy,1150,145,52,30,3.0),(0,cy,1230,147,86,30,2.8),(0,cy,1290,147,92,30,2.8),(0,cy,1350,146,96,30,2.8),(0,cy,1396,139,88,30,2.7),(0,cy,1432,134,52,30,2.7),(0,cy,1470,122,15,20,2.7)]
fr=W(obj=shell(fs,2.6)).intersect(bx(-BIG,BIG,-BIG,-34,1000,1500))
fr=fr.cut(bx(-104,104,-BIG,-52,1289,1356))                                       # LiDAR slot
T=cq.Location(V(0,-98,1262),V(1,0,0),40); wn=val(bx(-66,66,-60,0,-17,17).edges('|Y').fillet(14)).moved(T)
fr=fr.cut(W(obj=wn))
sp=bx(-SX,SX,-50,-30,1090,1310) if False else None
fr=fr.cut(bx(-142.8,142.8,-48.4,-30,1097,1300.5)).cut(bx(-140.4,140.4,-33,-30,1300,1480))
for s in(1,-1): fr=fr.cut(bx(*sorted((s*38,s*64)),-BIG,-34,1430.6,1435.6))                    # rain drain slots of the top deck
add('cover_chest_front',fr,'torso','cover',WHITE,rho=1.15,**C)
bz=val(bx(-65.8,65.8,-34,-12,-16.8,16.8).edges('|Y').fillet(13.8).cut(bx(-62.5,62.5,-40,0,-14,14).edges('|Y').fillet(12))).moved(T)
add('camera_bezel',bz,'torso','cover',BLK,rho=1.2,rough=.3)
inn=loft([(x[0],x[1],x[2],x[3],x[4],x[5],x[6]) for x in fs],2.8)
bay=bx(-103,103,-140,-49,1286,1288.4).union(bx(-103,103,-51.2,-49,1288,1357.6)).union(bx(-103,103,-140,-49,1356.4,1358.4).cut(bx(-33,33,-117,-51,1350,1360)).cut(cyl(31,(0,-84,1350),(0,0,1),20)))
for s in(1,-1): bay=bay.union(bx(*sorted((s*103,s*105.2)),-140,-49,1286,1358.4))
bay=bay.intersect(W(obj=inn)).cut(bx(-31,31,-71,-19,1270,1304.5))
add('lidar_bay',bay,'torso','cover',DARK,rho=1.2,rough=.7)
bs=[(0,98,1302,147,20,48,3.),(0,98,1370,144,20,46,3.),(0,98,1430,134,20,30,2.8),(0,98,1470,122,15,8,2.7)]
bk=W(obj=shell(bs,2.6)).intersect(bx(-BIG,BIG,98,BIG,1000,1500)).cut(bx(-85,85,90,200,1311,1371)).cut(cyl(20,(-105,100,1348),(0,1,0),80)).cut(cyl(12,(104,100,1356),(0,1,0),80)).cut(cyl(16,(104,100,1326),(0,1,0),80)).cut(bx(-140.4,140.4,90,122.6,1297,1303)).cut(bx(-140.4,140.4,90,121,1290,1312))
for s in(1,-1): bk=bk.cut(bx(*sorted((s*38,s*64)),100,BIG,1430.6,1435.6))
add('cover_chest_back',bk,'torso','cover',WHITE,rho=1.15,**C)
# side covers with air inlet louvres
for s,n in((1,'L'),(-1,'R')):
    x0,x1=(140.1,142.5) if s>0 else (-142.5,-140.1); sc=bx(x0,x1,-46,120,1100,1296).edges('|X').fillet(10)
    for i in range(6): sc=sc.cut(bx(x0-3,x1+3,14,72,1116+i*9,1121+i*9))
    add('cover_chest_side_'+n,sc,'torso','cover',WHITE,rho=1.15,**C)
    bt=val(bx(*sorted((s*122.5,s*134)),50,120,1100,1106.2)) 
    xa,xb=sorted((s*77,s*133.4)); y=cyl(58,(xa,35,1415),(1,0,0),xb-xa,55.6).intersect(bx(-200,200,-30,100,1415,1480)).union(bx(xa,xb,-23,-20.6,1374,1415)).union(bx(xa,xb,90.6,93,1374,1415))
    add('cover_shoulder_yoke_'+n,y,'torso','cover',WHITE,rho=1.15,**C)
co=shell([(0,18,1399.2,74,62,62,2.3),(0,18,1420,67,62,62,2.2),(0,18,1436,63.5,61,61,2.1)],2.2)
add('cover_neck_collar',co,'torso','cover',WHITE,rho=1.15,**C)
# rain deck: closes the top of the chest between collar, shoulder yokes, front and back cover
Z0,Z1=1428.,1430.4; ib=loft(bs,2.8); vol=W(obj=inn).union(W(obj=ib)).union(bx(-76.4,76.4,-20,90,1400,1460))
dk=bx(-133.4,133.4,-140,160,Z0,Z1).intersect(vol)
for s in(1,-1):
    dk=dk.cut(bx(*sorted((s*76.4,s*140)),-23.6,93.6,1400,1460)).cut(cyl(5.4,(s*104,102,1400),(0,0,1),60))
    dk=dk.union(bx(*sorted((s*64.4,s*76.4)),70.4,97.6,Z0,1438)).cut(bx(*sorted((s*66,s*77)),72,96,1400,1440))   # raised lip round the arm cable exit
dk=dk.cut(W(obj=loft([(0,18,1399.2,74,62,62,2.3),(0,18,1420,67,62,62,2.2),(0,18,1436,63.5,61,61,2.1)],-.4)))
add('cover_chest_deck',dk,'torso','cover',DARK,rho=1.15,rough=.6)
# bellows boot between collar and head flange (TPU)
bz_=[(0,11,1446+i*3.75,(47 if i%2==0 else 43.5),(47.5 if i%2==0 else 44),(54 if i%2==0 else 50.5),3.3) for i in range(7)]
def fold(off): 
    ws=[cq.Wire.assembleEdges([cq.Edge.makeSpline(section(cx,c_,z,a-off,b-off,d-off,n),periodic=True)]) for cx,c_,z,a,b,d,n in bz_]; return W(obj=cq.Solid.makeLoft(ws,True))
add('neck_boot_TPU',fold(0).cut(fold(1.3)),'head','cover',RUB,rho=1.15,rough=.85)
ls=shell([(hx-1,32,106,47,30,30,4),(hx-1,32,150,48.5,31,34,4),(hx-1,34,203,51,40,43,4)],2.)
add('cover_shin_lower',ls,'shin','cover',DARK,rho=1.2,rough=.6,mirror=True)
# ---------- arms ----------
ax,ay=214.,35.
ua=shell([(ax,ay,1194,36,34,38,2.6),(ax,ay,1240,40,39,42,2.6),(ax,ay,1293,39,38,40,2.6)],2.)
ua=W(obj=ua).cut(cyl(84,(0,45,1140),(1,0,0),300).intersect(bx(0,300,-100,20,1100,1260)))
add('cover_upper_arm',ua,'uarm','cover',WHITE,rho=1.15,mirror=True,**C)
fa=shell([(ax,ay,938,32,31,34,2.5),(ax,ay,1000,41,40,43,2.5),(ax,ay,1050,46,43,47,2.5),(ax,ay,1086,46,43,47,2.6)],2.)
fa=W(obj=fa).cut(cyl(72,(0,45,1140),(1,0,0),300).intersect(bx(0,300,-100,22,1000,1140)))
add('cover_forearm',fa,'farm','cover',WHITE,rho=1.15,mirror=True,**C)
sc=cyl(60.5,(ax,16,1415),(0,1,0),14,58).intersect(bx(186,400,-100,200,1412,1500)) 
add('cover_shoulder_rim',sc,'sh_pitch','cover',WHITE,rho=1.15,mirror=True,**C)
save()
