from skinlib import *
ax,ay,sz=214.,35.,1415.; ez=1140.; X=(1,0,0); Y=(0,1,0); Z=(0,0,1)
A=lambda n,s,l,c,m,**k: add(n,s,l,'cover',c,mirror=True,**dict(m,**k))
# angles about +Y from +X : + = down
A('v2_sh_drum',rev(arcprof(60.2,60.2,-2,47.5,.6)+[(58.2,47.5),(58.2,-2)],(ax,0,sz),Y).intersect(sector((ax,22,sz),Y,X,-126,126,120,70)),'sh_pitch',GRAPH,GM)
rc=disc_cap((ax,47.8,sz),Y,58.2,17.5).cut(sector((ax,56,sz),Y,X,180,272,90,60)).cut(bx(ax-13,ax+13,40,63,1340,1372)); A('v2_sh_rear_cap',big(rc),'sh_pitch',PEARL,PM)
def ringcap(n,o,d,r,l,h=6.5,R0=None,w=1.9,ring=True):
    c=disc_cap(o,d,r,h); R0=R0 or r*.70
    if ring: c=c.cut(rev([(R0-w-.2,h-1.2),(R0+w+.2,h-1.2),(R0+w+.2,h+9),(R0-w-.2,h+9)],o,d)); A('v2_ring_'+n,rev([(R0-w,h-1.1),(R0+w,h-1.1),(R0+w,h+1.1),(R0+w-.6,h+1.6),(R0-w+.6,h+1.6),(R0-w,h+1.1)],o,d),l,COPPER,CM,rho=1.2)
    A('v2_disc_'+n,c,l,PEARL,PM)
ringcap('shoulder',(ax,-16.5,sz),(0,-1,0),57.6,'sh_roll')
# front plate cover between shoulder disc and upper arm
br=W('XZ',origin=(0,-16.6,0)).polyline([(ax-37,1398),(ax+37,1398),(ax+31,1299),(ax-31,1299)]).close().extrude(4.2).edges('|Y and <Z').fillet(13).edges('<Y').fillet(1.8).cut(cyl(58.3,(ax,10,sz),(0,-1,0),60)); A('v2_sh_bridge',big(br),'sh_roll',PEARL,PM)
# yaw motor sleeve
# sleeve with a cable channel at the back: arm cables run down inside it, between bracket ring (r 48) and cover
sl=rev(arcprof(54,54,1284,1343,1.2)+[(52,1343),(52,1284)],(ax,ay,0),Z).cut(sector((ax,ay,1310),Z,(0,-1,0),-33,33,130,100))
co=rev([(0,1284),(68.6,1284),(69.8,1285.5),(69.8,1341.5),(68.6,1343),(0,1343)],(ax,ay,0),Z).intersect(sector((ax,ay,1310),Z,(0,1,0),-34,34,130,100)).edges('|Z').fillet(5)
ci=rev([(0,1270),(67.6,1270),(67.6,1360),(0,1360)],(ax,ay,0),Z).intersect(sector((ax,ay,1310),Z,(0,1,0),-31.6,31.6,130,140))
sl=sl.union(co.cut(cyl(52,(ax,ay,1270),Z,100))).cut(ci); A('v2_sh_yaw_sleeve',big(sl),'sh_roll',GRAPH,GM)
# ---- upper arm ----
UK=[(1186,ax,ay,40,38,43,2.5,2.6),(1206,ax,ay,42,40.5,45.5,2.4,2.6),(1240,ax,ay,43.5,42.5,47,2.3,2.6),(1268,ax,ay,44.5,43.5,47.5,2.3,2.5),(1282,ax,ay,44,43,47,2.3,2.5)]
o,i=tube_shell(UK,2.1,nv=26,nu=64); s=o.cut(i).cut(cyl(86,(0,45,ez),X,300).intersect(bx(0,300,-100,24,1100,1260)))
SM=[(46,1180),(47,1220),(44,1260),(36,1300)]; reg=lambda L,a,b:region([(-200,a)]+L+[(-200,b)],'YZ',400,0); g=ribbon(SM,1.2,'YZ',400,0)
f=big(s.intersect(reg(SM,1100,1320)).cut(g)); r=big(s.cut(reg(SM,1100,1320)).cut(g))
for k in range(4): r=r.cut(slot((ax-13.5+9*k,82,1238),3.8,46,60))
A('v2_upper_arm_front',f,'uarm',PEARL,PM); A('v2_upper_arm_rear',r,'uarm',GRAPH,GM)
# ---- elbow ----
dm=rev(arcprof(51.2,51.2,188.2,235.8,1.6)+[(49.1,235.8),(49.1,188.2)],(0,ay,ez),X).intersect(sector((212,ay,ez),X,(0,-1,0),-52,96,100,60)); A('v2_elbow_drum',dm,'uarm',GRAPH,GM)
ringcap('elbow',(244.7,ay,ez),X,36,'farm',h=5.5,w=1.6); ringcap('elbow_in',(180.2,ay,ez),(-1,0,0),26,'farm',h=4.,ring=False)
# ---- forearm ----
FK=[(936,ax,ay,31.5,30.5,33,2.5,2.6),(960,ax,ay,34.5,33.5,37,2.5,2.7),(1000,ax,ay,41,39.5,43.5,2.4,2.8),(1040,ax,ay,45.5,43.5,48,2.3,2.8),(1086,ax,ay,47,44,49.5,2.3,2.7)]
o,i=tube_shell(FK,2.1,nv=30,nu=64); s=o.cut(i).cut(cyl(76,(0,45,ez),X,300).intersect(bx(0,300,-100,26,1000,1160)))
SM=[(33,930),(39,960),(45,1000),(47,1040),(40,1092)]; g=ribbon(SM,1.2,'YZ',400,0); f=big(s.intersect(reg(SM,900,1100)).cut(g)); r=big(s.cut(reg(SM,900,1100)).cut(g))
for k in range(4): r=r.cut(slot((ax-13.5+9*k,82,1034),3.8,52,60))
A('v2_forearm_front',f,'farm',PEARL,PM); A('v2_forearm_rear',r,'farm',GRAPH,GM)
# ---- knitted wrist cuff + back of the hand ----
q=[]; n=15
for k in range(n):
    z=822+k*(934-822)/(n-1); b=(0,1.6)[k%2]; w=k/(n-1); q.append((z,215.6-1.6*w,35-1*w,35.4-3.6*w+b,33.0-3.4*w+b,39.5-6.*w+b,2.8,2.8))
P=grid(q,nu=48,nv=57,smooth=0); A('v2_wrist_cuff',W(obj=solid(P)).cut(W(obj=solid(offset(P,1.2)))),'wpitch',SOFT,dict(rho=.6,rough=.95))
hp=bx(231.2,234.6,-5,75,730,807).edges('|X').fillet(12).edges('>X').fillet(2.6); A('v2_hand_plate',hp,'hand',PEARL,PM)
save()
