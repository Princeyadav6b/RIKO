"""Chest cooling duct: fan curve against duct losses (old and new geometry with the SAME formulas). Delta AFB0812HH x2."""
import numpy as np, json, sys
from scipy.optimize import brentq
RHO,CP,MU=1.12,1007.,1.9e-5
QM,PM=37.43*4.719e-4,45.0                                   # one fan: free flow m3/s, shut-off Pa (Delta data sheet)
def geom(new):
    d=.0365; g=.0046; n=35
    # V3: air comes up through the open waist (28 cm2 measured in the base-plate plane), straight into 54 fins 184 x 38 x 136 mm, through the mid plate and two fans, out of the back grille
    if new=='v3': return dict(Ain=28.3e-4,Apl=72e-4,L=.136,Aex=8*.0062*.12*.84,nf=54,tf=.0005,W=.184,d=.038,Aop=2*.076*.038*.94,Amix=2*.076*.010,Ahood=.12*.034+.12*.02,H=.136+.09)
    if new=='old': return dict(Ain=2*6*.058*.005*.9, Apl=2*.016*d*.72, L=.174, Aex=6*.0075*.162*.8, nf=34)      # louvres 6x58x5 each side, plenum 16 mm high with the brake resistor in it, louvre row at the back
    return dict(Ain=2*(5*.0054*.074+.0008*1.+.028*.042)*.82, Apl=2*.054*d*.84, L=.136, Aex=8*.0067*.166*.84, nf=58, tf=.0008, Aop=2*.0965*.038*.94, Amix=2*.076*.0155, Ahood=2*.053*.0345+2*.027*.0165)      # side slots + slots in the base plate, 54 mm plenum, 8-blade grille; opening under the fans, 10 mm mixing space (+ mid plate), hood above the fans
def dp(Q,G):
    d=G.get('d',.0365); WD=G.get('W',.2); g=(WD-G['nf']*G.get('tf',.0011))/G['nf']; Af=(WD-G['nf']*G.get('tf',.0011))*d; v=Q/Af; Dh=2*g*d/(g+d); Re=RHO*v*Dh/MU; f=(96/Re if Re<2300 else .316/Re**.25)
    h=.5*RHO; pin=1.8*h*(Q/G['Ain'])**2; ppl=1.6*h*(Q/G['Apl'])**2; pf=(f*G['L']/Dh+1.3)*h*v*v; pt=1.1*h*(Q/(2*np.pi*.038**2*.8))**2; pex=1.9*h*(Q/G['Aex'])**2
    if 'Aop' in G: pt+=.5*h*(Q/G['Aop'])**2+.5*1.5*h*(Q/2/G['Amix'])**2+1.2*h*(Q/G['Ahood'])**2      # rear half of the fan face is fed through the mixing space
    return dict(inlet=pin,plenum=ppl,fins=pf,turn=pt,exhaust=pex)
def curve(q,n=2,s=1.): q=q/(n*QM*s); return PM*s*s*(1-q)**.9 if q<1 else 0.        # axial fan, falling curve
def solve(new,n=2,s=1.,draft=0.,block=0.):
    G=geom(new); G['Ain']*=1-block
    if n==1:                                                # one fan dead: part of the air runs back through its open face (K = 3)
        back=lambda p:.8*np.pi*.038**2*np.sqrt(max(p,0)*2/(RHO*3.)); F=lambda Q:(lambda p:curve(Q+back(p),1,s)-p)(sum(dp(Q,G).values()))
        Q=brentq(F,1e-6,QM*s*.999); return Q,G,dp(Q,G)
    F=lambda Q:curve(Q,n,s)+draft-sum(dp(Q,G).values()); Q=brentq(F,1e-6,n*QM*s*.999); return Q,G,dp(Q,G)
def temps(new,q,agx,Ta,n=2,s=1.,block=0.):
    """q: heat into the wall W, agx: AGX power"""
    Q,G,D=solve(new,n,s,0.,block); d=G.get('d',.0365); WD=G.get('W',.2); g=(WD-G['nf']*G.get('tf',.0011))/G['nf']; Af=(WD-G['nf']*G.get('tf',.0011))*d; v=Q/Af; Dh=2*g*d/(g+d); Re=RHO*v*Dh/MU; Nu=7.5 if Re<2300 else .023*Re**.8*.7**.4; h=Nu*.0275/Dh; A=G['nf']*2*G['L']*d
    eta=.92; dTa=q/(RHO*CP*Q); return dict(Q=Q*3600,CFM=Q/4.719e-4,frac=Q/(2*QM),v=v,Re=Re,h=h,air=Ta+dTa,wall=Ta+dTa/2+q/(h*A*eta),agx=Ta+dTa/2+q/(h*A*eta)+agx*.16,dp=D)
def natural(new,q,agx,Ta):
    """both fans stopped: hot air rises by itself. draught height = fins + space above them"""
    H=.136+.08 if new!='old' else .174+.02; G=geom(new); H=G.get('H',H); d=G.get('d',.0365); WD=G.get('W',.2)
    T=60.
    for _ in range(200):
        dT=max(T-Ta,1.); Q=brentq(lambda Q:RHO*9.81*H*dT*.5/(Ta+273+dT/2)-sum(dp(Q,G).values()),1e-7,.05); mc=RHO*CP*Q; g=(WD-G['nf']*G.get('tf',.0011))/G['nf']; h=7.5*.0275/(2*g*d/(g+d)); A=G['nf']*2*G['L']*d*.92; ntu=h*A/mc; Tn=Ta+q/(mc*(1-np.exp(-ntu))+1.1); T=.7*T+.3*Tn      # 1.1 W/K through covers and frame
    return dict(Q=Q*3600,wall=T,agx=T+agx*.16)
if __name__=='__main__':
    for new in('new','v3'):
        G=geom(new); print(new,{k:round(v*1e6) for k,v in G.items() if k[0]=='A'}); r=temps(new,72.5,40,45); print({k:(round(v,1) if not isinstance(v,dict) else {a:round(b,1) for a,b in v.items()}) for k,v in r.items()})
        for nm,q,a in(('normal',72.5,45),('max',130,90)): print(nm,[round(temps(new,q,a,T)['agx'],1) for T in(25,35,45)],'1 fan',round(temps(new,q,a,45,1)['agx'],1),'0 fan 35C',{k:round(v,1) for k,v in natural(new,q,a,35).items()})
