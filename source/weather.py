"""Head V2 weather parts: conformal meshes behind the vents, membranes behind mic holes and ears. Run after head.py"""
import sys, os; from lib import *; import lib
_c=os.getcwd(); sys.path.insert(0,'/tmp/head'); os.chdir('/tmp/head')
s=open('internals.py').read(); exec(s[s.index('from shell import outer_inner'):s.index('import clear as K')])
os.chdir(_c); L=cq.Location(V(0,0,HEAD0)); MESH=(.16,.165,.17); PT=(.75,.76,.77); hb=lambda *b:val(bx(*b))
def patch(cond,vec,off,box): 
    q=slab(_Pi,cond,tuple(np.array(vec)*off),vec).intersect(box); q=max(q.Solids(),key=lambda k:k.Volume()); assert q.isValid(); return q.moved(L)
add('head_weather_mesh_exhaust',patch(lambda x,y,z:(np.abs(x)<44)&(y>40)&(z>-6)&(z<86),(0,-.8,0),.4,hb(-36,36,40,120,2,75)),'head','thermal',MESH,mass=6,rough=.8,metal=.4)
for s_,n in((1,'L'),(-1,'R')):
    add('head_weather_mesh_intake_'+n,patch(lambda x,y,z:(x*s_>0)&(y>-2)&(y<76)&(z>-110)&(z<-58),(-s_*.8,0,0),.4,hb(*(sorted((s_*20,s_*90))),11,63,-99,-69)),'head','thermal',MESH,mass=3,rough=.8,metal=.4)
mm=[]
for x,y in((33,1.5),(-33,1.5),(0,34.5),(0,-31.5)): mm.append(patch(lambda X,Y,Z:(np.hypot(X-x,Y-y)<16)&(Z>60),(0,0,-.3),.5,val(cyl(3.4,(x,y,60),(0,0,1),80))))
add('head_weather_mic_membranes',mm,'head','sensor',PT,mass=.4,rough=.9)
save()
