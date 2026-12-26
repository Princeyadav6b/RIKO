"""Hand check of the 2.5:1 planetary (sun 48 driving, ring 72 fixed, 6 planets 12T, module 1.25). -> /tmp/body/gears.json"""
import json, math
m,zs,zr,zp,b,n=1.25,48,72,12,9.8,6; KL,KV=1.25,1.15; Y=.245                     # load sharing, dynamic, Lewis factor for 12 teeth
S=json.load(open('/tmp/body/sim.json')); J=['hip_roll','thigh','shin']; pk=max(S[k]['joint'][j]['peak'] for k in('walk_0.7','squat','one_leg','squat_hold') for j in J)
out=dict(ratio=1+zr/zs,assembly=(zr+zs)/n,planet_gap=2*(37.5*math.sin(math.pi/n))-(zp*m+2*.95*m))
for tag,Tout in(('motor peak 120 N.m',120*2.5*.97),('0.7 m/s walk peak',pk),('rated 34 N.m',34*2.5*.97)):
    Ts=Tout/2.5/.97; F=Ts*1000/(zs*m/2)/n*KL*KV; sb=F/(b*m*Y); u=zs/zp; sH=190*2.49*math.sqrt(F/(b*zp*m)*(u+1)/u); pin=2*F*5.6*32/(math.pi*6**3)
    out[tag]=dict(Tout=round(Tout,1),F_tooth=round(F),bending=round(sb),contact=round(sH),pin=round(pin),pin_pressure=round(2*F/(6*b),1)); print(tag,out[tag])
print({k:v for k,v in out.items() if not isinstance(v,dict)}); json.dump(out,open('/tmp/body/gears.json','w'),indent=1)
