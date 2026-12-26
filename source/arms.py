"""V3 arms: RobStride 10P in roll, yaw and elbow (57 mm bodies), CFRP upper-arm tube, BrainCo Revo 2 hand (maker's own mesh)."""
from lib import *
ax,ay,sz=SH; ez=ELB[2]; wz=WRP[2]; yz=WRR[2]; SX=124
AL=dict(color=ALU,metal=.75,rough=.42); CF=dict(color=CFP,rho=1.55,metal=0.,rough=.34)
def A(n,s,l,g='frame',**k): add(n,s,l,g,k.pop('color'),mirror=True,**k)
put_motor('sh_pitch','RS03',(SX+2.,ay,sz),(1,0,0),(0,1,0),'torso','sh_pitch')
RO=4.                                             # roll output face, points forward (-Y)
put_motor('sh_roll','10P',(ax,RO,sz),(0,-1,0),(-1,0,0),'sh_pitch','sh_roll')
# pitch bracket: hub on the RS03 flange + sleeve that carries the 10P by its front face
FR=RO+1.5
p=cyl(33,(SX+2.3,ay,sz),(1,0,0),6).union(cyl(37,(SX+7.3,ay,sz),(1,0,0),6)).union(cyl(33.4,(ax,FR,sz),(0,1,0),46)).union(bx(SX+7.3,ax-20,FR+3,FR+46,sz-21.4,sz+21.4)).cut(cyl(28.7,(ax,FR,sz),(0,1,0),80)).union(cyl(33.4,(ax,FR-4.,sz),(0,1,0),4.)).cut(cyl(18.2,(ax,FR-6,sz),(0,1,0),20))
p=p.cut(bx(SX+15,ax-34,FR-3,FR+50,sz-16,sz+16))
p=p.cut(cyl(15,(SX+1,ay,sz),(1,0,0),4) if False else cyl(9,(SX+1,ay,sz),(1,0,0),30))
A('sh_pitch_bracket',p,'sh_pitch',**AL)
# roll link: hub on the roll output, arm down in front, ring round the yaw motor
YO=1316.; YF_=FR-4.6                                # YF_: plane in front of the pitch bracket
RT=7.
r=cyl(17,(ax,RO-.3,sz),(0,-1,0),RO-YF_+RT-.3).union(cyl(26,(ax,YF_,sz),(0,-1,0),RT)).union(W('XZ',origin=(0,YF_,0)).moveTo(ax-26,sz).lineTo(ax+26,sz).lineTo(ax+20,YO+4).lineTo(ax-20,YO+4).close().extrude(RT))
r=r.union(cyl(33,(ax,ay,YO+1.5),(0,0,1),30)).union(bx(ax-20,ax+20,YF_-RT,ay-24,YO-2.5,YO+31.5)).cut(cyl(28.7,(ax,ay,YO+1.5),(0,0,1),70)).union(cyl(33,(ax,ay,YO-2.5),(0,0,1),4.)).cut(cyl(18.2,(ax,ay,YO-9),(0,0,1),30))
r=r.cut(bx(ax-11,ax+11,YF_-RT-1,YF_+1,YO+36,sz-32).edges('|Y').fillet(8)).cut(bx(ax-9,ax+9,YF_-1,ay-29,YO+3,YO+27))
r=r.cut(bx(ax-17,ax+17,ay+27.9,ay+40,YO-8,YO+40))                       # cable channel at the back
A('sh_roll_bracket',r,'sh_roll',**AL)
put_motor('sh_yaw','10P',(ax,ay,YO),(0,0,-1),(0,1,0),'sh_roll','uarm')
# upper arm: flange + carbon tube + elbow clamp
EO=ax+31.; EF=EO-1.5; RL=33.4
fl=cyl(16.8,(ax,ay,YO-.3),(0,0,-1),4.5).union(cyl(24,(ax,ay,YO-4.6),(0,0,-1),5)).union(cyl(23,(ax,ay,YO-9.5),(0,0,-1),18,20.05)).cut(cyl(6,(ax,ay,YO),(0,0,-1),12))
fl=fl.cut(comp(*[cyl(4.3,(ax+13.5*math.cos(math.radians(60*k)),ay+13.5*math.sin(math.radians(60*k)),YO-4.8),(0,0,-1),8) for k in range(6)]))
A('upper_arm_flange',fl,'uarm',**AL)
A('upper_arm_tube',cyl(20,(ax,ay,ez+38),(0,0,1),YO-9.7-(ez+38),18).cut(bx(ax-30,ax+30,ay-9,ay+9,ez+70,YO-40).edges('|X').fillet(8.8)),'uarm',**CF)
cl=cyl(RL,(EF-46,ay,ez),(1,0,0),46).union(cyl(23,(ax,ay,ez+20),(0,0,1),40)).union(bx(ax-20,ax+18,ay-22,ay+22,ez+16,ez+38)).cut(cyl(20.05,(ax,ay,ez+38),(0,0,1),40)).cut(cyl(28.7,(EF-60,ay,ez),(1,0,0),60)).union(cyl(RL,(EF,ay,ez),(1,0,0),4.)).cut(cyl(18.2,(EF-9,ay,ez),(1,0,0),20)).cut(bx(ax-11,ax+11,ay-11,ay+11,ez+20,ez+39))
cl=cl
A('elbow_clamp',cl,'uarm',**AL)
put_motor('elbow','10P',(EO,ay,ez),(1,0,0),(0,1,0),'uarm','farm')
A('bearing_elbow_support',cyl(12,(EO-68.6,ay,ez),(1,0,0),5,6),'farm',color=STEEL,rho=6.5,metal=1.,rough=.25)
A('elbow_support_boss',cyl(5.9,(EO-69,ay,ez),(1,0,0),6.).union(cyl(RL,(EO-63.2,ay,ez),(1,0,0),2.2)).union(cyl(RL,(EO-63.2,ay,ez),(1,0,0),16.,28.8)).cut(cyl(2.7,(EO-72,ay,ez),(1,0,0),20)).cut(bx(EO-72,EO-52.6,ay+10,ay+40,ez-7,ez+17)).cut(comp(*[bx(EO-70,EO-55,ay+18*math.cos(a)-5,ay+18*math.cos(a)+5,ez+18*math.sin(a)-5,ez+18*math.sin(a)+5) for a in(math.pi/2,math.pi*1.17,math.pi*1.83)])).cut(cl),'uarm',**AL)
# forearm: two CFRP cheeks to the clamp of the wrist-roll motor
RWO=1034.; XP=EO+4.6; XN=EO-69.
def cheek(x,t,r0): return W('YZ',origin=(x,0,0)).polyline([(ay-17,ez),(ay+17,ez),(ay+16,1050),(ay-16,1050)]).close().extrude(t).union(cyl(r0,(x,ay,ez),(1,0,0),t)).cut(W('YZ',origin=(x-1,0,0)).center(ay,1094).rect(15,26).extrude(t+2).edges('|X').fillet(6))
c1=cheek(XP,4.5,24).cut(comp(*[cyl(2.25,(XP-1,ay+13.5*math.cos(math.radians(60*k)),ez+13.5*math.sin(math.radians(60*k))),(1,0,0),9) for k in range(6)])); c2=cheek(XN-4.5+5,4.5,17).cut(cyl(12.05,(XN-6,ay,ez),(1,0,0),14))
A('elbow_hub',cyl(16.8,(EO+.3,ay,ez),(1,0,0),4.3).cut(cyl(6,(EO-2,ay,ez),(1,0,0),12)),'farm',**AL)
A('forearm_plate_outer',c1,'farm',**CF); A('forearm_plate_inner',c2,'farm',**CF)
f=cyl(33,(ax,ay,RWO+1.5),(0,0,1),34).union(bx(XN+5.1,XP-.1,ay-14,ay+14,1048,1066)).cut(cyl(28.7,(ax,ay,1000),(0,0,1),90)).union(cyl(33,(ax,ay,RWO-1.8),(0,0,1),3.3)).cut(cyl(22.3,(ax,ay,1000),(0,0,1),90)).cut(comp(*[bx(ax-10,ax+10,*sorted((ay+q*20,ay+q*50)),1042,1062) for q in(1,-1)]))
f=f.cut(bx(ax-17,ax+17,ay+28.,ay+40,RWO-6,RWO+40)); A('forearm_clamp',f,'farm',**AL)
A('bolts_forearm',bolts([(XP+4.5,ay+dy,1057) for dy in(-9,9)]+ring_pts((XP+4.5,ay,ez),(1,0,0),(0,1,0),13.5,6,0),(1,0,0),2.4,2.)+bolts([(XN+.5,ay+dy,1057) for dy in(-9,9)],(-1,0,0),2.4,2.),'farm',color=ALU,metal=.8,rough=.4)
put_motor('wrist_roll','RS00',(ax,ay,RWO),(0,0,-1),(0,1,0),'farm','wroll')
# wrist: tube to the pitch motor clamp
WO=ax+25.5; RC=31.6
w=cyl(20.5,(ax,ay,RWO-.3),(0,0,-1),2.6).union(cyl(22,(ax,ay,RWO-2.7),(0,0,-1),4)).union(cyl(16,(ax,ay,wz+24),(0,0,1),RWO-wz-29,13.6)).cut(bx(ax-20,ax+20,ay-7,ay+7,wz+48,RWO-20).edges('|X').fillet(6.8)).cut(cyl(9,(ax,ay,RWO+1),(0,0,-1),12))
w=w.union(cyl(RC,(WO-40,ay,wz),(1,0,0),38.5)).cut(cyl(28.7,(ax-60,ay,wz),(1,0,0),120)).union(cyl(RC,(WO-1.5,ay,wz),(1,0,0),2.8)).cut(cyl(22.3,(WO-3,ay,wz),(1,0,0),9))
A('wrist_link',w,'wroll',**AL)
put_motor('wrist_pitch','RS00',(WO,ay,wz),(1,0,0),(0,1,0),'wroll','wpitch')
YF=ay-23.
g=cyl(22,(WO+1.8,ay,wz),(1,0,0),4).union(bx(WO+1.8,WO+5.8,ay-14,ay+14,yz+1,wz)).union(cyl(25.8,(ax,YF-1.3,yz),(0,1,0),37.3)).union(bx(ax+20,WO+5.8,YF+10,YF+36,yz-3,yz+14))
g=g.cut(cyl(23.2,(ax,YF+1.5,yz),(0,1,0),60)).cut(cyl(17.8,(ax,YF-3,yz),(0,1,0),20)).union(cyl(20.5,(WO+.3,ay,wz),(1,0,0),1.6)).cut(cyl(8,(WO-2,ay,wz),(1,0,0),20))
A('wrist_pitch_link',g,'wpitch',**AL)
put_motor('wrist_yaw','RS05',(ax,YF,yz),(0,-1,0),(0,0,1),'wpitch','hand')
# hand adapter: from the front output flange, under the motor, to the hand base plate
HZ_=816.4
hb=cyl(16.8,(ax,YF-.3,yz),(0,-1,0),6).union(W('XZ',origin=(0,YF-1.9,0)).polyline([(ax-15,yz),(ax+15,yz),(ax+13,HZ_),(ax-13,HZ_)]).close().extrude(4.4)).union(bx(ax-15,ax+15,YF-6.3,ay+24,HZ_,HZ_+3.4).edges('|Z').fillet(4)).cut(cyl(8,(ax,ay,HZ_-1),(0,0,1),8))
A('hand_adapter',hb,'hand',**AL)
# palm-side camera (wide USB module) on the adapter, looks along the palm
cam=bx(ax-9,ax+9,YF-15,YF-6.4,HZ_-1,HZ_+17).edges('|Y').fillet(3); A('hand_camera_120deg',cam.union(cyl(4.4,(ax,YF-14,HZ_+5),(0,-.6,-.8),4.5)),'hand','sensor',color=BLK,rho=1.5,rough=.25)
save()
