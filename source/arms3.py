"""V3 arm shells."""
from skinlib import *
ax,ay,sz=SH; ez=ELB[2]; X=(1,0,0); Y=(0,1,0); Z=(0,0,1); EO=ax+31.
SK=dict(rho=1.05,rough=.30); DK=dict(rho=1.05,rough=.40)
A=lambda n,s,l,c,m,**k: add(n,s,l,'cover',c,mirror=True,**dict(m,**k))
def split(s,SM,z0,z1):
    cut=region([(-200,z0)]+SM+[(-200,z1)],'YZ',400,0); g=ribbon(SM,.9,'YZ',400,0); return big(s.intersect(cut).cut(g)),big(s.cut(cut).cut(g))
# shoulder: white shell of revolution about the roll axis (rear half on sh_pitch), front dome on sh_roll
r=rev([(35.2,18),(37.6,20),(38.4,34),(38,52),(35.5,63),(29,70.5),(18,73.8),(0,74.6),(0,72.8),(17.5,72),(28,68.9),(34,62),(36.2,52),(36.6,34),(35.9,21.5),(33.9,20)],(ax,0,sz),Y).cut(bx(100,ax-31,-20,90,sz-28,sz+28).union(bx(100,ax-15,-20,53,sz-22.4,sz+22.4))).cut(sector((ax,62,sz),Y,X,62,192,90,24).cut(cyl(27,(ax,40,sz),Y,60))).cut(bx(ax-14,ax+14,44,54,sz-42,sz-34)); A('v3_shoulder_back',big(r),'sh_pitch',PEARL,SK)
A('v3_shoulder_front',big(rev([(34.6,-3.2),(37.4,-4.6),(38,-7),(36,-12.5),(29,-16.6),(17,-18.6),(0,-19.2),(0,-17.4),(16.8,-16.8),(28,-15),(34.4,-11.6),(35.9,-7.4),(33.2,-5.2)],(ax,0,sz),Y).cut(bx(ax-26.4,ax+26.4,-10.6,0,1300,sz)).cut(cyl(26.4,(ax,0,sz),(0,-1,0),10.8))),'sh_roll',PEARL,SK)
A('v3_shoulder_collar',rev([(34.4,138.8),(36.6,139.4),(37.2,142),(37.2,161),(35.6,161),(35.6,142),(34.4,140.6)],(0,ay,sz),X).cut(cyl(39.4,(ax,-60,sz),Y,200)).cut(bx(136,164,54,84,1420,1446)),'sh_pitch',GRAPH,DK)
# yaw ring + front bridge
sl=rev([(33.4,1312),(37.6,1310.6),(38.4,1312.4),(38.4,1346),(37.2,1349.4),(33.4,1350.6),(33.4,1349),(36.4,1346.6),(36.4,1312.6),(33.4,1313.4)],(ax,ay,0),Z)
br=W('XZ',origin=(0,-10.7,0)).polyline([(ax-26,sz-8),(ax+26,sz-8),(ax+22,1311),(ax-22,1311)]).close().extrude(2.6).edges('|Y').fillet(5).edges('<Y').fillet(1.2).cut(cyl(38.4,(ax,0,sz),(0,-1,0),60)); sl=sl.cut(bx(ax-20.4,ax+20.4,-20,ay-20,1300,1360)).cut(bx(ax-17,ax+3,64,95,1334,1356)); A('v3_shoulder_yaw_ring',big(sl),'sh_roll',PEARL,SK); A('v3_shoulder_bridge',big(br),'sh_roll',PEARL,SK)
# upper arm
UK=[(1164,ax-1,ay,35.6,33.6,37,2.5,2.9),(1176,ax-1,ay,35.8,33.8,37.6,2.5,2.9),(1196,ax,ay,36.6,35.6,38.8,2.4,2.7),(1235,ax,ay,37.6,37.4,39.6,2.25,2.35),(1275,ax,ay,38.2,38.2,39.6,2.15,2.2),(1307,ax,ay,38.2,38,39,2.1,2.1)]
o,i=tube_shell(UK,1.8,nv=28,nu=64); s=o.cut(i).cut(cyl(36.2,(0,ay,ez),X,400)).cut(cyl(73,(0,45,ez),X,400).intersect(bx(0,400,-100,26,1100,1260))); f,r=split(s,[(34,1160),(36,1220),(36,1270),(34,1320)],1100,1340); UR=r; A('v3_upper_arm_front',f,'uarm',PEARL,SK); A('v3_upper_arm_rear',r,'uarm',PEARL,SK)
# cable guard behind the elbow
gd=rev(arcprof(43.6,43.6,ax-37.5,ax+34,.6)+arcprof(42.1,42.1,ax+34,ax-37.5,.6),(0,ay,ez),X).intersect(sector((ax-2,ay,ez),X,(0,-1,0),142,213,120,90)); A('v3_elbow_guard',big(gd.cut(W(obj=val(UR)))),'uarm',GRAPH,DK)
# elbow caps
A('v3_disc_elbow',disc_cap((EO+6.4,ay,ez),X,27.4,8.2,t=1.5,crown=1.4).cut(bx(EO,EO+9.3,ay-17.4,ay+17.4,ez-60,ez)),'farm',GRAPH,DK); A('v3_disc_elbow_in',disc_cap((EO-68.4,ay,ez),(-1,0,0),20.4,4.6,t=1.4,crown=1.),'farm',GRAPH,DK)
# forearm (fixed part) and wrist-roll sleeve
FK=[(994,ax,ay,32.6,32.4,33.,2.1,2.1),(1012,ax,ay,35.4,34.6,35.8,2.2,2.2),(1036,ax+.4,ay,41,37.4,39.2,2.4,2.4),(1062,ax+.8,ay,45,39.4,41.8,2.6,2.6),(1100,ax+.8,ay,46,40,42.6,2.6,2.6)]
o,i=tube_shell(FK,1.8,nv=28,nu=64); s=o.cut(i).cut(cyl(37,(0,ay,ez),X,400)).cut(cyl(71,(0,45,ez),X,400).intersect(bx(0,400,-100,28,1040,1160))); f,r=split(s,[(34,980),(36,1020),(37,1060),(34,1110)],900,1120); A('v3_forearm_front',f,'farm',PEARL,SK); A('v3_forearm_rear',r,'farm',PEARL,SK)
A('v3_wrist_roll_sleeve',rev([(30.4,943),(31.2,942.4),(32.,960),(32.4,990),(31.4,992),(30.4,990),(30.2,960)],(ax,ay,0),Z),'wroll',PEARL,SK)
q=[]; n=17; CK=np.array([(826,2.4,34.6,32.6,32.6,2.6),(850,2.2,34.2,34,34,2.8),(884,1.6,34.6,36,38.6,3.6),(908,1.6,35.2,37.2,40.4,4.),(926,.8,33.4,34.8,38.4,2.9),(944,0,32.4,32.4,35.4,2.2)])
for k in range(n):
    z=826+k*(944-826)/(n-1); b=(0,1.4)[k%2]; x_,hw_,f_,b_,n_=[PchipInterpolator(CK[:,0],CK[:,i])(z) for i in range(1,6)]; q.append((z,ax+x_,ay,hw_+b,f_+b,b_+b,n_,n_))
P=grid(q,nu=56,nv=65,smooth=0); A('v3_wrist_cuff',big(W(obj=solid(P)).cut(W(obj=solid(offset(P,1.2)))).cut(bx(ax-11,ax+11,-20,16,815,839))),'wpitch',SOFT,dict(rho=.9,rough=.8))
save()
