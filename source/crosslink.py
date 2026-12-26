import json,numpy as np
for w in json.load(open('/tmp/body/wires_body.json')):
    P=np.array(w['pts'],float); ax=np.abs(P[:,0]); n=w['name']; b=[]
    if 'arm' in n and 'chest' not in n and 'shoulder pitch' not in n and (ax<143).any(): b.append('arm wire inside chest')
    m=(P[:,2]<1290)&(P[:,2]>780)
    if ('hand' in n) and ((ax>141)&(ax<160)&m).any(): b.append('hand wire bridges chest-forearm')
    if 'leg' in n and (P[:,2]<900).any() and (np.sign(P[P[:,2]<900][:,0])!=np.sign(P[-1,0])).any(): b.append('crosses to other leg')
    if 'leg' in n and 'chest' not in n and P[:,2].max()>1100: b.append('goes back up to chest')
    if b: print(n,b)
print('crosslink check done')
