import sim,re
src=open('sim.py').read(); a=src.index("    def walk(step"); b=src.index("    for st,Ts,n in(("); code='\n'.join(l[4:] for l in src[a:b].split('\n'))
g=dict(vars(sim)); g['Hh']=870.; exec(code,g); walk=g['walk']
for step,Ts,h in((240,.48,810),(240,.48,830),(240,.48,840),(300,.6,810),(300,.6,820),(200,.4,840),(200,.4,848),(350,.5,790),(350,.5,800),(320,.4,800),(320,.4,810)):
    s=walk(step,Ts,h); J=s['joint']; print(step,Ts,h,'v%.2f'%(step/Ts/1000),'P%.0f'%s['P'],'zmp',[round(x) for x in s['zmp_err']],{k:(round(J[k]['rms']),round(J[k]['peak']),round(J[k]['wmax']),round(J[k]['dT'])) for k in('hip_yaw','hip_roll','thigh','shin','ankle_A')})
