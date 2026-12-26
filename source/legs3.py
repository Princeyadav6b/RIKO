"""V3 leg shells: white thigh and shin, dark closed joints, full shoe."""
from skinlib import *
hx,hy=HIP[:2]; KZ=KNEE[2]; HZ=HIP[2]; X=(1,0,0); cx=hx-1
SK=dict(rho=1.05,rough=.30); DK=dict(rho=1.05,rough=.40); AL=dict(rho=2.7,rough=.42,metal=.45)
A=lambda n,s,l,c,m,g='cover',**k: add(n,s,l,g,c,mirror=True,**dict(m,**k))
cylx=lambda r,y,z,x0=-40,x1=220: cyl(r,(x0,y,z),X,x1-x0)
half=lambda y0,y1,z0,z1: bx(-40,220,y0,y1,z0,z1)
def split(s,SM,z0,z1):
    cut=region([(-200,z0)]+SM+[(-200,z1)],'YZ',300,-60); g=ribbon(SM,.9,'YZ',300,-60); return big(s.intersect(cut).cut(g)),big(s.cut(cut).cut(g))
# ---------- thigh ----------
TK=[(548,cx,30,50,50,45,2.8,2.8),(585,cx,30,51.8,53,47,2.7,2.8),(640,cx,30,54.6,59,51,2.5,2.6),(705,cx,30,57.8,65.5,56,2.35,2.45),(765,cx,30,60,69.5,60,2.25,2.35),(812,cx,30,60.4,70,60.5,2.2,2.3),(846,cx,30,58.8,67,58,2.2,2.3)]
o,i=tube_shell(TK,2.,nv=40); th=o.cut(i)
th=th.cut(cylx(70.8,hy,HZ)).cut(sector((hx,hy,HZ),X,(0,-1,0),-100,45.5,170,240)).cut(cylx(70.8,hy,KZ)).cut(cylx(84,38,KZ).intersect(half(40,220,400,620))).cut(cylx(112,hy,HZ).intersect(half(44,220,700,900)))
f,r=split(th,[(40,500),(40,560),(41,640),(42,720),(40,790),(36,860)],480,900); A('v3_thigh_front',f,'thigh',PEARL,SK); A('v3_thigh_rear',r,'thigh',PEARL,SK)
# ---------- shin ----------
SH_=[(108,cx,43,48,45,44,3.2,4.4),(140,cx,44.5,49.8,47,43.5,3.1,4.5),(180,cx,46,53.8,50,42.8,2.8,4.6),(225,cx,47.5,62,52,41.8,2.6,4.7),(275,cx,48,68.6,58.5,41.5,2.6,4.8),(325,cx,48,71.6,65,41.5,2.6,5.),(372,cx,48,71.6,71,41.,2.6,4.8),(410,cx,47,67.6,74,37,2.5,3.7)]
o,i=tube_shell(SH_,2.,nv=44); sh=o.cut(i)
sh=sh.cut(cylx(70.8,hy,KZ)).cut(cylx(90,42,KZ).intersect(half(42,220,300,480)))
low=[(-60,112),(5,113),(30,118),(60,128),(130,142)]; sh=sh.cut(region([(-60,60)]+low+[(130,60)],'YZ',300,-60))
f,r=split(sh,[(30,100),(33,150),(40,210),(43,280),(42,350),(38,420)],60,460)
from tess import load
pl_=[load(n_).translate(V(*d_)) for n_ in('shin_plate_inner_L','shin_plate_outer_L') for d_ in((.7,0,0),(-.7,0,0),(0,-.8,0))]; v0=val(f).Volume(); f=big(f.cut(W(obj=pl_[0].fuse(*pl_[1:])))); print('shin front cut by plates mm3',round(v0-val(f).Volume()))
A('v3_shin_front',f,'shin',PEARL,SK); A('v3_shin_rear',r,'shin',PEARL,SK)
# ---------- hip + knee: dark aluminium drums on heat pads ----------
x0,x1=hx-33.5,hx+32.6; RD=67.6; BU=1.4; t=1.2
def drum(z,a0,a1): p=arcprof(RD,RD,x0,x1,BU); q=[(a-t,h) for a,h in p]; return rev(p+q[::-1],(0,hy,z),X).intersect(sector(((x0+x1)/2,hy,z),X,(0,-1,0),a0,a1,140,x1-x0+4))
A('v3_knee_drum',drum(KZ,-62,54),'thigh',GRAPH,AL); A('v3_hip_drum',drum(HZ,-44,118),'hip_roll',GRAPH,AL)
def pads(z,L_,br): return [max(val(W(obj=val(cyl(74,(hx-30,hy,z),X,42).cut(cyl(60.25,(hx-40,hy,z),X,70)))).intersect(sector((hx-9,hy,z),X,(0,-1,0),a-11,a+11,140,60)).intersect(rev([(0,x0)]+[(a_-t-.05,h) for a_,h in arcprof(RD,RD,x0,x1,BU)]+[(0,x1)],(0,hy,z),X)).cut(W(obj=load(br)))).Solids(),key=lambda q_:q_.Volume()) for a in L_]
A('v3_heat_pads_knee',pads(KZ,(-42,-4,34),'thigh_knee_clamp_L'),'thigh',(.30,.31,.33),AL,g='thermal',rho=2.); A('v3_heat_pads_hip',pads(HZ,(-28,20,66,100),'hip_roll_bracket_L'),'hip_roll',(.30,.31,.33),AL,g='thermal',rho=2.)
def disc(n,z,r,x,d,l,h=5.,c=GRAPH): A('v3_disc_'+n,disc_cap((x,hy,z),(d,0,0),r,h,t=1.7,crown=1.6),l,c,DK)
disc('hip',HZ,46,hx+43.4,1,'thigh',h=4.6); disc('knee',KZ,59.4,hx+40.6,1,'shin',h=6.2); disc('knee_in',KZ,35,hx-42.6,-1,'shin',h=4.6)
# hip roll motor at the back: one smooth dark cap
RY=hy+68; YB=RY+GT+42.5
c=rev([(63.4,RY+3),(64.,RY+30),(63.4,YB+9),(60.5,YB+15.5),(53,YB+19.2),(30,YB+20.8),(0,YB+21.2),(0,YB+19.4),(30,YB+19),(52,YB+17.5),(59,YB+14),(61.7,YB+9),(62.2,RY+30),(61.6,RY+3)],(hx,0,HZ),(0,1,0)).cut(bx(hx-34,hx+34,RY-2,YB+9,HZ+40,HZ+90)).cut(bx(hx-34,hx+34,RY-2,YB+9.2,HZ+44,HZ+90))
hb_=bx(hx-16,hx+16,YB+7,YB+18.6,HZ+44,945.4); hd=bx(hx-17.6,hx+17.6,YB+8.4,YB+20.2,HZ+48,947).edges('|Y').edges('>Z').fillet(5).edges('>Y').fillet(1.5).cut(hb_).cut(cyl(58.6,(hx,100,HZ),(0,1,0),YB+19.4-100)); c=c.cut(hb_).union(hd)          # small hood over the hip roll cables
A('v3_hip_rear_cap',big(c),'hip_yaw',GRAPH,AL,rho=2.7)
# ---------- shoe ----------
FK=[(15.8,hx,-17,47,128,127,3.,3.),(24,hx,-17,48,129,127.5,3.,3.),(36,hx,-17,47.6,124,125,2.9,3.),(47,hx,-17,45.6,108,120,2.7,3.),(58,hx,-17,42.6,84,113,2.5,2.9),(68,hx,-17,39.6,62,106,2.4,2.8),(78,hx,-17,37,46,99,2.3,2.7)]
o,i=tube_shell(FK,2.,nv=30,nu=96); ft=o.cut(i).cut(region([(-200,120),(-75,120),(-55,77),(-30,74),(-14,62),(3,46),(60,45.6),(150,45.6),(150,120)],'YZ',300,-60)); f=big(ft)
q=[]; n=15; BK=np.array([(46.2,43.4,46,45.),(57,46.6,46.6,46.2),(72,46.8,47.6,45.6),(92,46.8,47.,45.2),(107,46.6,43.4,45.),(143,48.4,43.4,44.8)])
for k in range(n):
    z=46.2+k*(143-46.2)/(n-1); b=(0,1.6)[k%2]; hw_,f_,b_=[PchipInterpolator(BK[:,0],BK[:,i])(z) for i in(1,2,3)]; q.append((z,cx,41,hw_+b,f_+b,b_+b,3.3,4.4))
AP=grid(q,nu=60,nv=49,smooth=0); A('v3_ankle_bellows',big(W(obj=solid(AP)).cut(W(obj=solid(offset(AP,1.2)))).cut(region([(-80,220)]+[(y,z-.6) for y,z in low]+[(130,220)],'YZ',300,-60))),'shin',SOFT,DK,rho=.9,rough=.8); print('shoe',round(val(f).Volume()/1000))
f=big(f.cut(W(obj=load('foot_frame_L'))).cut(W(obj=load('foot_load_cells_L')))); A('v3_foot_shell',f,'foot',PEARL,SK)
save()
