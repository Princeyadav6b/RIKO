"""side section of the chest with the air path -> images/12_airflow.png (cut at x = 60)"""
import json, numpy as np, trimesh, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Polygon; from shapely.geometry import Polygon as SP, box; from shapely.ops import polygonize, unary_union
XA,XB,ZS=60.,60.,1311.; R=json.load(open('/tmp/body/reg.json')); T=json.load(open('/tmp/body/thermal.json')); fig,a=plt.subplots(figsize=(13.5,11)); plt.rcParams['font.family']='Liberation Sans'
COL=dict(cover='#d9dcdb',frame='#9aa3a7',compute='#3f7a58',power='#c08a3e',thermal='#5d7f97',sensor='#4a4f55',motor='#7b8488',other='#b7bdc0')
for r in R:
    if r['link'] not in('torso','torso_L','torso_R','pelvis','pelvis0_L','pelvis0_R'): continue
    d=np.load(f"/tmp/body/m/{r['name']}.npz"); m=trimesh.Trimesh(d['v'],d['f'],process=True)
    if m.bounds[1][2]<1000: continue
    acc=[]
    for x,lo,hi in((XA,900,ZS),(XB,ZS,1600)):
        if m.bounds[0][0]>x or m.bounds[1][0]<x: continue
        s=m.section((1,0,0),(x,0,0))
        if s is None: continue
        ps=[]
        for e in s.discrete:
            q=np.c_[e[:,1],e[:,2]]
            if len(q)>3:
                p=SP(q).buffer(0)
                if p.area>1: ps.append(p)
        ps.sort(key=lambda p:-p.area); o=None
        for p in ps: o=p if o is None else o.symmetric_difference(p)
        if o is not None: acc.append(o.intersection(box(-400,lo,400,hi)))
    if not acc: continue
    out=unary_union(acc)
    if out.is_empty: continue
    c=COL.get(r['group'],COL['other']); n=r['name']
    if n in('v3_abdomen','v3_battery_door','v3_pelvis_shell','v3_neck_dish'): c='#555d62'
    if n.startswith('battery'): c='#d9b27a'
    for g in(out.geoms if hasattr(out,'geoms') else [out]):
        if g.geom_type!='Polygon': continue
        a.add_patch(Polygon(np.array(g.exterior.coords),fc=c,ec='#1c2326',lw=.7)); [a.add_patch(Polygon(np.array(h.coords),fc='#f4f5f4',ec='#1c2326',lw=.5)) for h in g.interiors]
def arr(P,c,w=5,rad=0.):
    for p,q in zip(P,P[1:]): a.add_patch(FancyArrowPatch(p,q,arrowstyle='-|>,head_length=9,head_width=6',connectionstyle=f'arc3,rad={rad}',lw=w,color=c,shrinkA=0,shrinkB=0,zorder=9,mutation_scale=1.3,alpha=.92))
B,O,H='#1f77b4','#e08a2c','#cf3a24'
json.dump(1,open('/tmp/body/_sec_ok','w')); a.set_aspect('equal'); a.set_xlim(-300,310); a.set_ylim(1000,1500); a.axis('off'); fig.patch.set_facecolor('#f4f5f4')
D=T['duct_normal'].get('35') or T['duct_normal'][35]; M_=T['duct_max'].get('35') or T['duct_max'][35]
a.add_patch(Polygon([(6.5,1160),(44,1160),(44,1296),(6.5,1296)],fc='#5d7f97',ec='none',alpha=.38,zorder=3)); [a.plot([6.5,44],[z,z],color='#5d7f97',lw=.6,alpha=.7,zorder=3) for z in range(1170,1296,12)]
arr([(-60,1058),(4,1084)],B,5,-.15); arr([(120,1052),(48,1084)],B,5,.15); arr([(26,1090),(26,1150)],B); arr([(26,1158),(26,1222)],O); arr([(26,1230),(26,1296)],O); arr([(48,1348),(92,1358)],H,5,-.2); arr([(98,1354),(205,1340)],H)
def lab(x,y,t,p,ha='left',c='#1c2326'): a.annotate(t,p,(x,y),ha=ha,va='center',fontsize=13,color='white',bbox=dict(boxstyle='round,pad=.35',fc=c,ec='none'),arrowprops=dict(arrowstyle='-',color='#1c2326',lw=1.3),zorder=12)
lab(-290,1040,'Thandi hawa: khuli kamar se\nchaaron taraf se andar',(-56,1060),c=B); lab(-290,1130,'Seedha upar, koi mod nahi',(14,1128)); lab(-290,1225,'54 patle fins: computer aur\nDC-DC ki garmi yahan nikalti hai',(12,1236)); lab(-290,1330,'2 fan, 80 mm. PWM se\ndheere chalte hain',(14,1332)); lab(-290,1440,'Network, 5G board. Computer\naur boards aage ki taraf',(-30,1392)); lab(172,1420,'Garam hawa\npeeth ki jaali se bahar',(130,1360),c=H); lab(172,1200,'Battery hawa ke\nraaste se alag',(124,1200))
a.set_title(f"Chhaati ka side section. Baayein aage, daayein peeche. Hisaab: {D['CFM']:.0f} CFM (2 fan poori speed par)",fontsize=15,loc='left',color='#1c2326'); plt.tight_layout(); plt.savefig('/tmp/body/r_air.png',dpi=95,facecolor=fig.get_facecolor()); print('air section ok')
