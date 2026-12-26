from skinlib import *
hx,hy=100.,30.; KZ=475.; HZ=870.; X=(1,0,0)
A=lambda n,s,l,c,m,g='cover',**k: add(n,s,l,g,c,mirror=True,**dict(m,**k))
cylx=lambda r,y,z,x0=-20,x1=220: cyl(r,(x0,y,z),X,x1-x0)
half=lambda y0,y1,z0,z1: bx(-20,220,y0,y1,z0,z1)
# ================= THIGH: white front armour + graphite rear panel with a vertical air path =================
TK=[(548,99,30,48.5,57,52,2.5,2.9),(585,99,30,50.5,62,54,2.45,2.8),(640,99,30,54,69,58,2.4,2.7),(705,99,30,57.5,75,62.5,2.35,2.6),(765,99,30,60,78,65,2.35,2.6),(812,99,30,60.5,78,65,2.35,2.6),(846,99,30,59.5,76,62,2.4,2.6)]
o,i=tube_shell(TK,2.4,nv=40); th=o.cut(i)
th=th.cut(cylx(77.5,hy,HZ)).cut(sector((100,hy,HZ),X,(0,-1,0),-100,45.5,190,240)).cut(cylx(76.5,hy,KZ)).cut(cylx(95,38,KZ).intersect(half(40,220,400,620))).cut(cylx(122,hy,HZ).intersect(half(44,220,700,900)))
SEAM=[(44,500),(45.5,560),(48,640),(50,720),(47,790),(40,860)]
cutT=region([(-200,480)]+[(y,z) for y,z in SEAM]+[(-200,900)],'YZ',300,-40); gap=ribbon(SEAM,1.3,'YZ',300,-40)
ft=big(th.intersect(cutT).cut(gap)); rt=big(th.cut(cutT).cut(gap))
for z in(612,642,672): 
    for x in(76,88,100,112,124): rt=rt.cut(slot((x,95,z-14*(z>0)*0),4.2,22,80))
for k in range(5): rt=rt.cut(slot((76+12*k,95,728),4.2,34,80))
A('v2_thigh_front',ft,'thigh',PEARL,PM); A('v2_thigh_rear',rt,'thigh',GRAPH,GM)
# ================= SHIN: white blade + graphite calf =================
SK=[(108,99,31,46.5,33,35,3.0,3.4),(135,99,32,48.5,36,38,2.8,3.4),(170,99,34,55,43,47,2.6,3.6),(210,99,36,68,57.5,64,2.65,4.4),(250,99,36,75.5,66.5,69.5,2.75,4.6),(310,99,36,76.5,69,71,2.7,4.0),(362,99,36,74.5,68.5,69,2.75,3.4),(404,99,36,69,62,63,2.6,3.)]
o,i=tube_shell(SK,2.4,nv=44); sh=o.cut(i)
sh=sh.cut(cylx(76.5,hy,KZ)).cut(cylx(98,42,KZ).intersect(half(42,220,300,480)))
# slanted ankle cut: high at the back (push rods leave here), low at the front (shin guard)
low=[(-60,111),(8,113),(26,124),(42,152),(56,186),(72,206),(130,214)]
sh=sh.cut(region([(-60,60)]+low+[(130,60)],'YZ',300,-40))
SS=[(30,100),(34,150),(43,210),(47,280),(46,350),(40,420)]
cutS=region([(-200,60)]+SS+[(-200,460)],'YZ',300,-40); gap=ribbon(SS,1.3,'YZ',300,-40)
from tess import load
pl_=[load(n_).translate(V(*d_)) for n_ in('shin_plate_inner_L','shin_plate_outer_L') for d_ in((.7,0,0),(-.7,0,0),(0,-.8,0))]
fs=big(big(sh.intersect(cutS).cut(gap)).cut(cq.Workplane(obj=pl_[0]).add(pl_[1]).combine() if False else W(obj=pl_[0].fuse(*pl_[1:])))); rs=big(sh.cut(cutS).cut(gap))
for k in range(5): 
    rs=rs.cut(slot((75+12*k,100,247),4.2,34,80)).cut(slot((75+12*k,100,340),4.2,34,80))
A('v2_shin_front',fs,'shin',PEARL,PM); A('v2_shin_rear',rs,'shin',GRAPH,GM)
# ================= KNEE + HIP: crowned drums and side discs =================
AL=dict(rho=2.7,rough=.5,metal=.25)
def drum(z,a0,a1,x0=65.2,x1=132.6,r=69.8,bul=3.2,t=1.5):
    p=arcprof(r,r,x0,x1,bul); q=[(a-t,h) for a,h in p]; s=rev(p+q[::-1],(0,hy,z),X); return s.intersect(sector(((x0+x1)/2,hy,z),X,(0,-1,0),a0,a1,140,x1-x0+4))
# sector angle: 0 = front (-Y), + = down
kn=drum(KZ,-62,54); band=rev(arcprof(73.35,73.35,96.2,101.6,.05,3)+arcprof(70.,70.,101.6,96.2,0,3),(0,hy,KZ),X).intersect(sector((99,hy,KZ),X,(0,-1,0),-62,54,140,40))
A('v2_knee_cap',kn.cut(rev(arcprof(75,75,96,101.8,0,3)+arcprof(71.9,71.9,101.8,96,0,3),(0,hy,KZ),X)),'thigh',GRAPH,AL)
from tess import load as bl_
def pads(z,L_,br): return [max(val(W(obj=val(cyl(74,(70,hy,z),X,42).cut(cyl(60.25,(60,hy,z),X,70)))).intersect(sector((91,hy,z),X,(0,-1,0),a-11,a+11,140,60)).intersect(rev([(0,65.2),(68.3,65.2)]+[(a_-1.55,h) for a_,h in arcprof(69.8,69.8,65.2,132.6,3.2)]+[(68.3,132.6),(0,132.6)],(0,hy,z),X)).cut(W(obj=bl_(br)))).Solids(),key=lambda q_:q_.Volume()) for a in L_]
A('v2_heat_pads_knee',pads(KZ,(-42,-4,34),'thigh_knee_clamp_L'),'thigh',(.42,.44,.47),AL,g='thermal')
A('v2_heat_pads_hip',pads(HZ,(-28,20,66,100),'hip_roll_bracket_L'),'hip_roll',(.42,.44,.47),AL,g='thermal')
A('v2_knee_band',band.cut(rev(arcprof(71.95,71.95,90,110,0,3)+arcprof(60,60,110,90,0,3),(0,hy,KZ),X)),'thigh',COPPER,CM,rho=1.2)
hp=drum(HZ,-44,118); A('v2_hip_drum',hp,'hip_roll',GRAPH,AL)
def disc(n,z,r,x,d,l,h=6.5,ring=True,dim=11):
    c=disc_cap((x,hy,z),(d,0,0),r,h); R0=r*.70
    c=c.cut(rev([(R0-2.1,h-1.2),(R0+2.1,h-1.2),(R0+2.1,h+9),(R0-2.1,h+9)],(x,hy,z),(d,0,0))) if ring else c
    A('v2_disc_'+n,c,l,PEARL,PM)
    if ring: A('v2_ring_'+n,rev([(R0-1.9,h-1.1),(R0+1.9,h-1.1),(R0+1.9,h+1.1),(R0+1.3,h+1.6),(R0-1.3,h+1.6),(R0-1.9,h+1.1)],(x,hy,z),(d,0,0)),l,COPPER,CM,rho=1.2)
disc('hip',HZ,46,143.0,1,'thigh',h=4.5); disc('knee',KZ,59.5,143.0,1,'shin')
disc('knee_in',KZ,37,57.4,-1,'shin',h=5,ring=False)
# ================= FOOT =================
FK=[(-140.5,100,36.6,24,1,9,3,2.6),(-134,100,36.6,34,1,13,3,2.6),(-118,100,36.6,42,1,17.5,3,2.6),(-85,100,36.6,46,1,23,3,2.6),(-50,100,36.6,45.5,1,28.5,3,2.6),(-22,100,36.6,43,1,34.5,3,2.6),(-9,100,36.6,41.5,1,37.5,3,2.6)]
o,i=tube_shell(FK,2.3,nv=26,axis='y'); ft=o.cut(i.intersect(bx(0,200,-136.5,20,0,200))).intersect(bx(0,200,-200,100,36.6,120))
ft=ft.cut(cyl(50,(0,30,80),X,220)).cut(bx(77,123,-22,20,30,49))
A('v2_foot_shell',big(ft),'foot',PEARL,PM)
save()
